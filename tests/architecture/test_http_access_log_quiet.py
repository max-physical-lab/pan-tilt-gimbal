"""Successful GET request lines were over 85 % of Lyra's journal (2026-10-12 measurement) and push the evidence of an incident out of it."""

from __future__ import annotations

import pytest

from gimbal_control_api import Handler as ControlHandler
from gimbal_fan_api import Handler as FanHandler
from gimbal_panel import Handler as PanelHandler

REQUEST_LINE = '"%s" %s %s'


def _logged(handler_class: type, *args: object, format: str = REQUEST_LINE, capsys: pytest.CaptureFixture[str]) -> str:
    handler = object.__new__(handler_class)
    handler.log_message(format, *args)
    return capsys.readouterr().err


@pytest.mark.parametrize("handler_class", [ControlHandler, FanHandler, PanelHandler])
@pytest.mark.parametrize("request_line", ["GET /api/status HTTP/1.1", "HEAD /api/status HTTP/1.1"])
@pytest.mark.parametrize("code", ["200", "204", "304"])
def test_successful_reads_are_not_logged(handler_class: type, request_line: str, code: str, capsys: pytest.CaptureFixture[str]) -> None:
    assert _logged(handler_class, request_line, code, "-", capsys=capsys) == ""


@pytest.mark.parametrize("handler_class", [ControlHandler, FanHandler, PanelHandler])
@pytest.mark.parametrize(
    ("request_line", "code"),
    [("POST /api/path HTTP/1.1", "200"), ("PUT /api/x HTTP/1.1", "204"), ("GET /api/status HTTP/1.1", "404"), ("GET /api/status HTTP/1.1", "500")],
)
def test_commands_and_failures_are_still_logged(handler_class: type, request_line: str, code: str, capsys: pytest.CaptureFixture[str]) -> None:
    err = _logged(handler_class, request_line, code, "-", capsys=capsys)
    assert request_line in err and code in err


@pytest.mark.parametrize("handler_class", [ControlHandler, FanHandler, PanelHandler])
def test_notices_that_are_not_request_lines_are_still_logged(handler_class: type, capsys: pytest.CaptureFixture[str]) -> None:
    assert "code 400, message Bad request" in _logged(handler_class, "Bad request", format="code 400, message %s", capsys=capsys)
