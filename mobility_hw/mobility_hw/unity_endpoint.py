#!/usr/bin/python3
"""ROS-TCP endpoint for Unity (the stock ros_tcp_endpoint server) with Nagle off.

The stock endpoint and Unity's ROS-TCP connector both leave Nagle's algorithm on: a small
message written while the previous one is not yet acknowledged waits for that ACK, and
Linux delays ACKs by up to ~40 ms. Unseen while a rendered frame (100 ms at 10 fps) sits in
the loop; with lockstep (one exchange after another) it was THE limit: ~38 ms per exchange
(2026-11-28, 26 vs 520 exchanges/s). This runs the unmodified server and only sets, on the
Unity connection:
  TCP_NODELAY  our small writes go out at once,
  TCP_QUICKACK (re-armed after every read) we ACK at once, so Unity's own Nagle (which we
               cannot switch off from here) releases its next write without the 40 ms wait.
Same parameters as default_server_endpoint (ROS_IP, ROS_TCP_PORT).
"""
import socket

import rclpy


def main(args=None):
    from ros_tcp_endpoint import TcpServer
    from ros_tcp_endpoint.client import ClientThread

    quickack = getattr(socket, "TCP_QUICKACK", None)
    init, recvall = ClientThread.__init__, ClientThread.recvall

    def patched_init(self, conn, *a, **k):
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        init(self, conn, *a, **k)

    def patched_recvall(conn, size, flags=0):
        data = recvall(conn, size, flags)
        if quickack is not None:
            try:
                conn.setsockopt(socket.IPPROTO_TCP, quickack, 1)
            except OSError:
                pass
        return data

    ClientThread.__init__ = patched_init
    ClientThread.recvall = staticmethod(patched_recvall)

    rclpy.init(args=args)
    server = TcpServer("UnityEndpoint")
    server.get_logger().info("Unity endpoint with TCP_NODELAY + TCP_QUICKACK (mobility_hw)")
    server.start()
    server.setup_executor()
    server.destroy_nodes()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
