"""Direct JSON-RPC transport for the AUBO controller."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from http.client import HTTPConnection
import json
from time import perf_counter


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

    def new_connection(self):
        return HTTPConnection(self.host, 9012, timeout=self.timeout, source_address=self.source)

    def preconnect(self):
        return SingleUseStream(self)

    def exchange(self, request):
        with closing(self.new_connection()) as connection:
            return self.exchange_on(connection, request)

    @staticmethod
    def exchange_on(connection, request):
        body = json.dumps(request, allow_nan=False)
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


class SingleUseStream:
    """One handshake ahead. Only the caller can send a request, exactly once."""

    def __init__(self, rpc):
        self.rpc = rpc
        self.current = None
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="AUBO TCP")
        self.pending = self.pool.submit(self._dial)

    def _dial(self):
        conn = self.rpc.new_connection()
        began = perf_counter()
        try:
            conn.connect()
            conn.auto_open = False
            return conn, (perf_counter() - began) * 1000
        except Exception:
            conn.close()
            raise

    def wait_ready(self, timeout):
        self.pending.result(timeout=timeout)

    def prepare(self, timeout):
        if self.current is not None:
            raise RuntimeError("Previous AUBO connection unused")
        self.current, self.connect_ms = self.pending.result(timeout=timeout)
        self.pending = self.pool.submit(self._dial)

    def call(self, method, *params):
        if self.current is None:
            raise RuntimeError("No prepared AUBO connection")
        conn, self.current = self.current, None
        with closing(conn):
            request = self.rpc.request(method, params)
            return self.rpc.result(request, self.rpc.exchange_on(conn, request))

    @staticmethod
    def _discard(future):
        if not future.cancelled() and future.exception() is None:
            future.result()[0].close()

    def close(self):
        if self.current is not None:
            self.current.close()
            self.current = None
        self.pending.add_done_callback(self._discard)
        self.pool.shutdown(wait=False, cancel_futures=True)
