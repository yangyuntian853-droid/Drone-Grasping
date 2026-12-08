"""Direct JSON-RPC transport for the AUBO controller."""

from contextlib import closing
from http.client import HTTPConnection
import json


class AuboRpc:
    def __init__(self, host, source_ip=None, timeout=2):
        self.host = host
        self.source = (source_ip, 0) if source_ip else None
        self.timeout = timeout
        self.request_id = 0

    def __call__(self, method, *params):
        self.request_id += 1
        request_id = self.request_id
        body = json.dumps(
            {"jsonrpc": "2.0", "id": request_id, "method": method, "params": params},
            allow_nan=False,
        )
        with closing(HTTPConnection(
            self.host, 9012, timeout=self.timeout, source_address=self.source,
        )) as connection:
            headers = {"Content-Type": "application/json", "Connection": "close"}
            connection.request("POST", "/jsonrpc", body, headers)
            with connection.getresponse() as response:
                if response.status != 200:
                    raise RuntimeError(f"{method}: HTTP {response.status}")
                message = json.loads(response.read())
        if not isinstance(message, dict) or message.get("id") != request_id:
            raise RuntimeError(f"{method}: mismatched JSON-RPC response")
        if "result" not in message or "error" in message:
            raise RuntimeError(f"{method}: {message.get('error', 'missing result')}")
        return message["result"]
