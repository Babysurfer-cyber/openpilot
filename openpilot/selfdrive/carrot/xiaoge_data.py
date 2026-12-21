#!/usr/bin/env python3
"""Xiaoge data and vision service entry point."""

import json
import socket
import struct
import threading
import time
import traceback

from openpilot.common.realtime import Ratekeeper


class XiaogeDataBroadcaster:
  def __init__(self):
    self.tcp_port = 7711
    self.sequence = 0
    self.device_ip = self.get_ip_address()
    self.clients: dict[tuple[str, int], socket.socket] = {}
    self.clients_lock = threading.Lock()
    self.server_socket: socket.socket | None = None
    self.server_running = False
    self.vision_service = None
    self.vision_server = None

  @staticmethod
  def get_ip_address() -> str:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except OSError:
      return "127.0.0.1"

  @staticmethod
  def recvall(sock: socket.socket, length: int) -> bytes | None:
    data = bytearray()
    while len(data) < length:
      packet = sock.recv(length - len(data))
      if not packet:
        return None
      data.extend(packet)
    return bytes(data)

  def send_packet_to_client(self, conn: socket.socket, packet: bytes) -> bool:
    try:
      conn.sendall(struct.pack("!I", len(packet)))
      conn.sendall(packet)
      return True
    except OSError:
      return False

  def handle_client(self, conn: socket.socket, addr: tuple[str, int]) -> None:
    print(f"Client connected from {addr}")
    with self.clients_lock:
      self.clients[addr] = conn
    try:
      while self.server_running:
        command = self.recvall(conn, 4)
        if not command:
          break
        if struct.unpack("!I", command)[0] == 2:
          conn.sendall(struct.pack("!I", 0))
    except OSError:
      pass
    finally:
      with self.clients_lock:
        self.clients.pop(addr, None)
      conn.close()
      print(f"Client {addr} disconnected")

  def start_tcp_server(self) -> None:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
        self.server_socket = server_socket
        server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server_socket.bind(("0.0.0.0", self.tcp_port))
        server_socket.listen(5)
        print(f"Xiaoge data TCP server listening on port {self.tcp_port}")
        while self.server_running:
          try:
            conn, addr = server_socket.accept()
          except OSError:
            if self.server_running:
              raise
            break
          threading.Thread(target=self.handle_client, args=(conn, addr), daemon=True).start()
    except OSError as error:
      if self.server_running:
        print(f"Xiaoge data TCP server error: {error}")
    finally:
      self.server_socket = None

  def start_vision_server(self) -> None:
    from openpilot.selfdrive.carrot.xiaoge.v_asm_server import create_server

    self.vision_service, self.vision_server = create_server()
    print("Xiaoge vision server listening on port 8082")
    self.vision_server.serve_forever()

  def broadcast_to_clients(self, packet: bytes) -> None:
    with self.clients_lock:
      clients = dict(self.clients)
    for addr, conn in clients.items():
      if not self.send_packet_to_client(conn, packet):
        with self.clients_lock:
          self.clients.pop(addr, None)
        conn.close()

  def shutdown(self) -> None:
    self.server_running = False
    if self.vision_service is not None:
      self.vision_service.running = False
    if self.vision_server is not None:
      self.vision_server.shutdown()
      self.vision_server.server_close()
    if self.server_socket is not None:
      self.server_socket.close()
    with self.clients_lock:
      for conn in self.clients.values():
        conn.close()
      self.clients.clear()

  def collect_broadcast_data(self) -> dict[str, dict[str, float | int]] | None:
    # ms-xy1.0: the only vehicle broadcast was Tesla DAS road data; the EV6 HDA2 build has none.
    return None

  def create_packet(self, data: dict[str, dict[str, float | int]]) -> bytes:
    return json.dumps({
      "version": 1,
      "sequence": self.sequence,
      "timestamp": time.monotonic(),
      "ip": self.device_ip,
      "data": data,
    }).encode()

  def broadcast_data(self) -> None:
    self.server_running = True
    threading.Thread(target=self.start_tcp_server, daemon=True).start()
    threading.Thread(target=self.start_vision_server, daemon=True).start()
    rk = Ratekeeper(20, print_delay_threshold=None)
    try:
      while self.server_running:
        data = self.collect_broadcast_data()
        if data is not None:
          self.broadcast_to_clients(self.create_packet(data))
          self.sequence += 1
        rk.keep_time()
    except KeyboardInterrupt:
      pass
    except Exception as error:
      print(f"XiaogeDataBroadcaster error: {error}")
      traceback.print_exc()
    finally:
      self.shutdown()


def main() -> None:
  XiaogeDataBroadcaster().broadcast_data()


if __name__ == "__main__":
  main()
