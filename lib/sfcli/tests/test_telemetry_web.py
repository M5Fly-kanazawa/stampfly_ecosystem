#!/usr/bin/env python3
"""
test_telemetry_web.py - `sf telemetry --web` accepts this PC only
test_telemetry_web.py - `sf telemetry --web` はこの PC だけで受け付ける
"""

from unittest import mock

from sfcli.commands import telemetry_web


def test_listens_on_loopback_only():
    server = mock.Mock()
    server.serve_forever.side_effect = KeyboardInterrupt
    with mock.patch.object(telemetry_web, "ThreadingHTTPServer", return_value=server) as make, \
         mock.patch.object(telemetry_web, "_udp_listener"):
        assert telemetry_web.serve(5006, 5005, open_browser=False) == 0
    assert make.call_args.args[0] == ("127.0.0.1", 5006)
