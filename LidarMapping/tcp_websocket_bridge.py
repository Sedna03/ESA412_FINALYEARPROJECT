#!/usr/bin/env python3
"""
TCP-to-WebSocket Bridge for LiDAR WiFi Connection

This script bridges TCP connections from the ESP-01 WiFi module to WebSocket connections
for use by the web-based LiDAR mapping application.

Usage:
    python tcp_websocket_bridge.py [--esp-host 192.168.4.1] [--esp-port 8080] [--ws-port 8081]

Requirements:
    pip install websockets

Configuration:
    ESP-01 AP: STM32_LIDAR_MAP (default IP: 192.168.4.1)
    TCP Server: Port 8080 (ESP-01)
    WebSocket Server: Port 8081 (this bridge)
    Web App: Connect to ws://localhost:8081
"""

import asyncio
import websockets
import argparse
import logging
import binascii
import time
from typing import Set, Optional

# Configure logging
logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(levelname)s - %(message)s'
)
logger = logging.getLogger(__name__)


class TCPWebSocketBridge:
    """Bridges TCP connections to WebSocket clients"""
    
    def __init__(self, esp_host: str = "192.168.4.1", esp_port: int = 8080, ws_port: int = 8081):
        self.esp_host = esp_host
        self.esp_port = esp_port
        self.ws_port = ws_port
        self.tcp_reader: Optional[asyncio.StreamReader] = None
        self.tcp_writer: Optional[asyncio.StreamWriter] = None
        self.websocket_clients: Set[websockets.WebSocketServerProtocol] = set()
        self.tcp_connected = False
        # Diagnostics / metrics
        self.packets_received_tcp = 0
        self.packets_forwarded_ws = 0
        self.packets_dropped_ws = 0
        self._last_stats_time = time.time()
    
    async def connect_to_esp(self) -> bool:
        """Connect to ESP-01 TCP server"""
        try:
            self.tcp_reader, self.tcp_writer = await asyncio.open_connection(
                self.esp_host, self.esp_port
            )
            self.tcp_connected = True
            logger.info(f"Connected to ESP-01 at {self.esp_host}:{self.esp_port}")
            return True
        except Exception as e:
            logger.error(f"Failed to connect to ESP-01: {e}")
            self.tcp_connected = False
            return False
    
    async def disconnect_from_esp(self) -> None:
        """Disconnect from ESP-01"""
        if self.tcp_writer:
            try:
                self.tcp_writer.close()
                await self.tcp_writer.wait_closed()
            except Exception as e:
                logger.error(f"Error closing TCP connection: {e}")
        self.tcp_connected = False
        self.tcp_reader = None
        self.tcp_writer = None
    
    async def read_from_esp(self) -> None:
        """Read data from ESP-01 and forward to all WebSocket clients"""
        if not self.tcp_reader:
            return
        
        try:
            while self.tcp_connected and self.tcp_reader:
                # Read data from ESP-01
                data = await self.tcp_reader.read(4096)
                
                if not data:
                    logger.warning("ESP-01 connection closed")
                    self.tcp_connected = False
                    break
                
                # Diagnostics log
                self.packets_received_tcp += 1
                ts = time.time()
                hexpref = binascii.hexlify(data[:32]).decode('ascii')
                logger.info(f"TCP RX {self.esp_host}:{self.esp_port} len={len(data)} ts={ts:.3f} hex={hexpref}{'...' if len(data)>32 else ''}")

                # Forward to all connected WebSocket clients concurrently with timeouts
                if self.websocket_clients:
                    clients_snapshot = set(self.websocket_clients)

                    async def send_with_timeout(ws):
                        try:
                            await asyncio.wait_for(ws.send(data), timeout=0.2)
                            return (ws, True, None)
                        except Exception as e:
                            return (ws, False, e)

                    coros = [send_with_timeout(ws) for ws in clients_snapshot]
                    results = await asyncio.gather(*coros, return_exceptions=False)

                    # Process results
                    to_remove = set()
                    for ws, ok, err in results:
                        if ok:
                            self.packets_forwarded_ws += 1
                        else:
                            self.packets_dropped_ws += 1
                            logger.warning(f"Dropping WS client {ws.remote_address} due to send error: {err}")
                            to_remove.add(ws)

                    for ws in to_remove:
                        self.websocket_clients.discard(ws)

                # Periodic stats
                if time.time() - self._last_stats_time > 2.0:
                    self._last_stats_time = time.time()
                    logger.info(f"BRIDGE STATS rx={self.packets_received_tcp} fwd={self.packets_forwarded_ws} dropped={self.packets_dropped_ws}")
        
        except asyncio.CancelledError:
            logger.info("ESP-01 reader task cancelled")
        except Exception as e:
            logger.error(f"Error reading from ESP-01: {e}")
        finally:
            await self.disconnect_from_esp()
    
    async def handle_websocket_client(self, websocket) -> None:
        """Handle a new WebSocket client connection"""
        client_addr = websocket.remote_address
        logger.info(f"WebSocket client connected: {client_addr}")
        self.websocket_clients.add(websocket)
        
        try:
            async for message in websocket:
                # WebSocket messages from app to ESP-01 (for future use)
                if self.tcp_writer:
                    try:
                        if isinstance(message, bytes):
                            self.tcp_writer.write(message)
                        else:
                            self.tcp_writer.write(message.encode())
                        await self.tcp_writer.drain()
                    except Exception as e:
                        logger.error(f"Error sending to ESP-01: {e}")
        except websockets.exceptions.ConnectionClosed:
            logger.info(f"WebSocket client disconnected: {client_addr}")
        except Exception as e:
            logger.error(f"WebSocket error: {e}")
        finally:
            self.websocket_clients.discard(websocket)
            logger.info(f"Removed WebSocket client: {client_addr}")
    
    async def run(self) -> None:
        """Run the bridge"""
        logger.info(f"TCP-WebSocket Bridge starting")
        logger.info(f"  ESP-01 TCP: {self.esp_host}:{self.esp_port}")
        logger.info(f"  WebSocket: 0.0.0.0:{self.ws_port}")
        logger.info(f"  Web App: ws://localhost:{self.ws_port}")
        
        # Start WebSocket server
        async with websockets.serve(self.handle_websocket_client, "0.0.0.0", self.ws_port):
            logger.info(f"WebSocket server listening on 0.0.0.0:{self.ws_port}")
            
            while True:
                # Try to connect to ESP-01
                if not self.tcp_connected:
                    logger.info("Attempting to connect to ESP-01...")
                    if await self.connect_to_esp():
                        # Start reading from ESP-01
                        read_task = asyncio.create_task(self.read_from_esp())
                    else:
                        # Retry in 5 seconds
                        await asyncio.sleep(5)
                else:
                    # Keep bridge running
                    await asyncio.sleep(1)


async def main():
    parser = argparse.ArgumentParser(
        description="TCP-to-WebSocket bridge for LiDAR WiFi connections"
    )
    parser.add_argument(
        "--esp-host",
        default="192.168.4.1",
        help="ESP-01 TCP server host (default: 192.168.4.1)"
    )
    parser.add_argument(
        "--esp-port",
        type=int,
        default=8080,
        help="ESP-01 TCP server port (default: 8080)"
    )
    parser.add_argument(
        "--ws-port",
        type=int,
        default=8081,
        help="Local WebSocket server port (default: 8081)"
    )
    
    args = parser.parse_args()
    
    bridge = TCPWebSocketBridge(
        esp_host=args.esp_host,
        esp_port=args.esp_port,
        ws_port=args.ws_port
    )
    
    try:
        await bridge.run()
    except KeyboardInterrupt:
        logger.info("Bridge shutting down...")
        await bridge.disconnect_from_esp()


if __name__ == "__main__":
    asyncio.run(main())
