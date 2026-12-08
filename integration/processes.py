"""Ownership and cleanup of session resources, independent of MAVLink."""

import os
import signal
import subprocess
import time
from collections.abc import Callable, Iterable
from pathlib import Path


def finish_cleanup(
    callbacks: Iterable[Callable[[], object]], primary: BaseException | None = None
) -> None:
    errors: list[Exception] = []
    for callback in callbacks:
        try:
            callback()
        except Exception as error:
            errors.append(error)
    if errors:
        failure = ExceptionGroup("session cleanup failures", errors)
        if primary is not None:
            primary.add_note(str(failure) + ": " + "; ".join(str(e) for e in errors))
        else:
            raise failure


class Processes:
    """Own only processes started by this session; terminate them on Ctrl-C/error."""

    def __init__(self, run, runtime):
        self.run, self.settings = Path(run), runtime
        self.children, self.handles, self.cleanups = [], [], []
        self.closed = False

    def start(self, name, command):
        log = (self.run / (name + ".log")).open("x")
        self.handles.append(log)
        child = subprocess.Popen(
            command, cwd=self.run, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        self.children.append((name, child))
        return child

    def service(self, service):
        child = self.start(service["name"], service["command"])
        # Register ownership before a readiness probe can fail.
        if service.get("cleanup"):
            self.cleanups.append(service["cleanup"])
        if service.get("ready_command"):
            deadline = time.monotonic() + self.settings["process_start_timeout_s"]
            while time.monotonic() < deadline:
                if child.poll() is not None:
                    raise RuntimeError(f"{service['name']} exited; inspect its log")
                ready = subprocess.run(
                    service["ready_command"],
                    capture_output=True,
                    text=True,
                    timeout=max(0.001, deadline - time.monotonic()),
                )
                if ready.returncode == 0 and ready.stdout.strip() == service["ready_output"]:
                    break
                time.sleep(self.settings["process_poll_s"])
            else:
                raise RuntimeError(f"{service['name']} did not become ready")

    def check(self):
        for name, child in self.children:
            if child.poll() is not None:
                raise RuntimeError(
                    f"{name} exited with {child.returncode}; inspect {self.run / name}.log"
                )

    def close(self):
        if self.closed:
            return
        self.closed = True
        callbacks = []
        # Terminate every process before waiting; a failed cleanup must not stop
        # another process, container or log from being released.
        for _, child in reversed(self.children):
            callbacks.append(lambda child=child: self.stop(child))
        for command in reversed(self.cleanups):
            callbacks.append(
                lambda command=command: subprocess.run(
                    command,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=self.settings["process_start_timeout_s"],
                    check=True,
                )
            )
        callbacks.extend(log.close for log in self.handles)
        finish_cleanup(callbacks)

    def stop(self, child):
        if child.poll() is None:
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        try:
            child.wait(timeout=self.settings["shutdown_timeout_s"])
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait(timeout=self.settings["shutdown_timeout_s"])
