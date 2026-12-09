"""Direct JSON-RPC transport for the AUBO controller."""

from contextlib import closing
from http.client import HTTPConnection
import json


class AuboRpcError(RuntimeError):
    def __init__(self, method, error):
        self.code = error.get("code") if isinstance(error, dict) else None
        super().__init__(f"{method}: {error}")


class AuboRpc:
    def __init__(self, host, source_ip=None, timeout=2):
        self.host = host
        self.source = (source_ip, 0) if source_ip else None
        self.timeout = timeout
        self.request_id = 0

    def __call__(self, method, *params):
        request = self.request(method, params)
        return self.result(request, self.exchange(request))

    def request(self, method, params):
        self.request_id += 1
        return {"jsonrpc": "2.0", "id": self.request_id, "method": method, "params": params}

    def batch(self, methods):
        """Read several no-argument status methods in a single HTTP exchange."""
        requests = [self.request(method, ()) for method in methods]
        messages = self.exchange(requests)
        if not isinstance(messages, list) or len(messages) != len(requests):
            raise RuntimeError("Unexpected AUBO batch response.")
        indexed = {msg.get("id"): msg for msg in messages if isinstance(msg, dict)}
        return [self.result(request, indexed.get(request["id"])) for request in requests]

    def exchange(self, request):
        body = json.dumps(request, allow_nan=False)
        with closing(HTTPConnection(
            self.host, 9012, timeout=self.timeout, source_address=self.source,
        )) as connection:
            headers = {"Content-Type": "application/json", "Connection": "close"}
            connection.request("POST", "/jsonrpc", body, headers)
            with connection.getresponse() as response:
                if response.status != 200:
                    label = request["method"] if isinstance(request, dict) else "AUBO batch"
                    raise RuntimeError(f"{label}: HTTP {response.status}")
                return json.loads(response.read())

    @staticmethod
    def result(request, message):
        method = request["method"]
        if not isinstance(message, dict) or type(message.get("id")) is not int or message["id"] != request["id"]:
            raise RuntimeError(f"{method}: mismatched JSON-RPC response")
        if "result" not in message or "error" in message:
            raise AuboRpcError(method, message.get("error", "missing result"))
        return message["result"]
