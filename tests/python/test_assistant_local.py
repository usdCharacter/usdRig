#!/usr/bin/env python
import json
import os
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch

os.environ["USDRIG_USER_DIR"] = tempfile.mkdtemp(prefix="usdrig_assistant_")

import rigexec_test_env

rigexec_test_env.SetupPluginTest()

from usdRigAssistant import host, providers, web  # noqa: E402

Local = providers.Local


def _Check(condition, message):
    if not condition:
        raise AssertionError(message)


class _Store(object):
    available = True

    def __init__(self):
        self.records = {}

    def get(self, key):
        return self.records.get(key)

    def set(self, key, record):
        self.records[key] = record

    def delete(self, key):
        self.records.pop(key, None)


class _Handler(BaseHTTPRequestHandler):
    seen = []

    def log_message(self, *args):
        pass

    def _Record(self):
        _Handler.seen.append((self.path, self.headers.get("Authorization")))

    def do_GET(self):
        self._Record()
        body = json.dumps({"data": [{"id": "tiny"}, {"id": "big"}]}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        self._Record()
        self.rfile.read(int(self.headers.get("Content-Length") or 0))
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.end_headers()
        for piece in ("Hel", "lo"):
            chunk = {"choices": [{"delta": {"content": piece}}]}
            self.wfile.write(("data: %s\n\n" % json.dumps(chunk)).encode())
        self.wfile.write(b"data: [DONE]\n\n")


def _Serve():
    server = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def TestAddresses():
    parse = Local.parse_address
    _Check(parse("192.168.1.20:11434") ==
           ("http://192.168.1.20:11434/v1", "192.168.1.20"), "host and port")
    _Check(parse("gpu-box") == (None, "gpu-box"), "a machine alone")
    _Check(parse("  ") == (None, ""), "nothing typed")
    _Check(parse("https://llm.example.com") ==
           ("https://llm.example.com/v1", "llm.example.com"), "a full url")
    _Check(parse("http://gpu-box:8000/v1/") ==
           ("http://gpu-box:8000/v1", "gpu-box"), "already complete")
    _Check(parse("gpu-box:1234/api") ==
           ("http://gpu-box:1234/api/v1", "gpu-box"), "a path keeps its v1")
    _Check(parse("gpu-box:notaport") == (None, ""), "a bad port is refused")

    _Check(web.is_this_computer("http://localhost:11434/v1") and
           web.is_this_computer("http://127.0.0.1:1/v1") and
           web.is_this_computer("http://[::1]:1/v1"), "loopback")
    _Check(not web.is_this_computer("http://192.168.1.20:11434/v1"),
           "another machine")
    for url in ("http://192.168.1.20:1/v1", "http://10.0.0.4/v1",
                "http://gpu-box:1/v1", "http://render.local/v1",
                "http://169.254.3.3/v1"):
        _Check(web.is_local_network(url), "on the network: " + url)
    for url in ("https://llm.example.com/v1", "http://8.8.8.8/v1"):
        _Check(not web.is_local_network(url), "elsewhere: " + url)


def TestServersKeepTheirOwnModelAndKey():
    prefs, store = {}, _Store()
    local = Local(store=store, prefs=prefs)
    _Check(local.status() == "Not set up." and local.servers() == [],
           "nothing to start with")

    local.base_url = "localhost:11434"
    _Check(local.base_url == "http://localhost:11434/v1" and
           not local.is_remote, "this computer")
    local.model = "tiny"
    local.save_api_key("near-key")
    _Check(store.records == {"local.api_key": {"api_key": "near-key"}},
           "this computer keeps the key name it always had")

    local.base_url = "192.168.1.20:11434"
    _Check(local.is_remote and local.direct, "another machine")
    _Check("sent to that computer" in local.status(), local.status())
    _Check(local.model == "" and local.saved_api_key() is None,
           "a new server starts with neither the model nor the key")
    local.model = "big"
    local.save_api_key("far-key")
    _Check(store.records.get("local.api_key.192.168.1.20:11434") ==
           {"api_key": "far-key"}, "the key is saved for that server")
    local.name_server(local.base_url, "Workstation")

    local.base_url = "http://localhost:11434/v1"
    _Check(local.model == "tiny" and local.saved_api_key() == "near-key",
           "going back restores the model and the key")
    servers = local.servers()
    _Check([s["url"] for s in servers] ==
           ["http://localhost:11434/v1", "http://192.168.1.20:11434/v1"],
           "both are remembered: %r" % servers)
    _Check(servers[1]["model"] == "big" and
           Local.server_label(servers[1]).startswith("Workstation"),
           "with its model and name")
    _Check("this computer" in Local.server_label(servers[0]), "labelled")

    local.forget_server("192.168.1.20:11434")
    _Check(len(local.servers()) == 1 and
           "local.api_key.192.168.1.20:11434" not in store.records,
           "forgetting drops the server and its key")
    local.forget_server(local.base_url)
    _Check(local.base_url == "" and local.status() == "Not set up.",
           "forgetting the one in use leaves none chosen")

    legacy = Local(store=_Store(),
                   prefs={host.USER_PREF.AI_LOCAL_URL: "http://box:1/v1"})
    _Check([s["url"] for s in legacy.servers()] == ["http://box:1/v1"],
           "a server saved before the list existed is listed")


def TestRequestsReachAServerPastADeadProxy():
    server = _Serve()
    port = server.server_address[1]
    dead = "http://127.0.0.1:9"
    env = {"HTTP_PROXY": dead, "http_proxy": dead, "NO_PROXY": "",
           "no_proxy": ""}
    try:
        with patch.dict(os.environ, env):
            local = Local(store=_Store(), prefs={})
            local.base_url = "127.0.0.1:%d" % port
            local.save_api_key("secret")
            _Handler.seen = []
            _Check(local.list_models() == ["tiny", "big"], "models")
            said = "".join(local.stream_chat(
                [{"role": "user", "content": "hi"}], "system", model="tiny"))
            _Check(said == "Hello", "streamed reply: %r" % said)
            _Check(_Handler.seen == [
                ("/v1/models", "Bearer secret"),
                ("/v1/chat/completions", "Bearer secret")],
                "requests: %r" % _Handler.seen)

            known = (("Missing", "http://localhost:9/v1"),
                     ("Fake", "http://localhost:%d/v1" % port))
            with patch.object(Local, "KNOWN_SERVERS", known):
                found = Local.find_servers("127.0.0.1", timeout=2.0)
            _Check(found == [("Fake", "http://127.0.0.1:%d/v1" % port,
                              ["tiny", "big"])], "found: %r" % found)
    finally:
        server.shutdown()
        server.server_close()


def main():
    TestAddresses()
    TestServersKeepTheirOwnModelAndKey()
    TestRequestsReachAServerPastADeadProxy()
    print("test_assistant_local: OK")


if __name__ == "__main__":
    main()
