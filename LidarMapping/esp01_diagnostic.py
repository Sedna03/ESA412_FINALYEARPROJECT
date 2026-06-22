#!/usr/bin/env python3
"""
ESP-01 Diagnostic Tool

Helps troubleshoot WiFi connectivity issues by testing ESP-01 TCP server.
"""

import socket
import time
import sys

def test_esp_tcp_connection(host="192.168.4.1", port=8080, timeout=5):
    """Test if ESP-01 TCP server is accessible"""
    print(f"\n=== ESP-01 Diagnostic Tool ===")
    print(f"Target: {host}:{port}")
    print(f"Timeout: {timeout}s\n")
    
    try:
        print(f"[1/3] Attempting to connect to ESP-01 TCP server...")
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        
        result = sock.connect_ex((host, port))
        
        if result == 0:
            print(f"✓ SUCCESS: Connected to ESP-01 at {host}:{port}")
            print(f"\n[2/3] Testing data reception (5 seconds)...")
            
            sock.settimeout(1)
            data_received = False
            bytes_count = 0
            start_time = time.time()
            
            while time.time() - start_time < 5:
                try:
                    data = sock.recv(1024)
                    if data:
                        data_received = True
                        bytes_count += len(data)
                        print(f"  ✓ Received {len(data)} bytes")
                        
                        # Show first few bytes as hex
                        hex_str = " ".join(f"{b:02x}" for b in data[:32])
                        if len(data) > 32:
                            hex_str += " ..."
                        print(f"    Data (hex): {hex_str}")
                        
                except socket.timeout:
                    pass  # No data yet, keep trying
                except Exception as e:
                    break
            
            sock.close()
            
            if data_received:
                print(f"✓ Data reception: YES ({bytes_count} bytes total)")
                print(f"\n[3/3] Connection Status: WORKING ✓")
                print(f"\nESP-01 appears to be working correctly!")
                print(f"Data is being transmitted from the STM32 through ESP-01.")
                return True
            else:
                print(f"✗ Data reception: NO (no data received in 5 seconds)")
                print(f"\n[3/3] Connection Status: PARTIAL")
                print(f"\nESP-01 TCP server is running but NOT sending data.")
                print(f"\nPossible causes:")
                print(f"  • LiDAR is not running on the STM32")
                print(f"  • WiFi output is disabled in firmware")
                print(f"  • STM32 initialization failed")
                print(f"  • Data is being sent but WiFi output is blocked")
                return False
        else:
            print(f"✗ FAILED: Cannot connect to ESP-01 at {host}:{port}")
            print(f"\n[2/3] Connection Status: FAILED")
            print(f"\nPossible causes:")
            print(f"  • Computer not connected to STM32_LIDAR_MAP WiFi network")
            print(f"  • ESP-01 not powered or not initialized")
            print(f"  • ESP-01 TCP server not running")
            print(f"  • WiFi AP not broadcasting")
            print(f"  • Network/firewall blocking TCP port 8080")
            return False
            
    except socket.gaierror:
        print(f"✗ NETWORK ERROR: Cannot resolve {host}")
        print(f"\nMake sure you're connected to the STM32_LIDAR_MAP WiFi network.")
        return False
    except Exception as e:
        print(f"✗ ERROR: {e}")
        return False

def test_tcp_bridge(bridge_host="localhost", bridge_port=8081, timeout=3):
    """Test if TCP-WebSocket bridge is running"""
    print(f"\n=== TCP-WebSocket Bridge Status ===")
    print(f"Target: {bridge_host}:{bridge_port}\n")
    
    try:
        print(f"Attempting to connect to bridge...")
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        
        result = sock.connect_ex((bridge_host, bridge_port))
        
        if result == 0:
            sock.close()
            print(f"✓ Bridge is running on {bridge_host}:{bridge_port}")
            return True
        else:
            print(f"✗ Bridge not accessible on {bridge_host}:{bridge_port}")
            print(f"\nStart the bridge with:")
            print(f"  python tcp_websocket_bridge.py")
            return False
            
    except Exception as e:
        print(f"✗ ERROR: {e}")
        return False

def main():
    print("=" * 50)
    print("LiDAR WiFi Diagnostic Tool")
    print("=" * 50)
    
    # Test bridge
    bridge_ok = test_tcp_bridge()
    
    # Test ESP-01
    esp_ok = test_esp_tcp_connection()
    
    # Summary
    print(f"\n" + "=" * 50)
    print(f"SUMMARY:")
    print(f"  Bridge:  {'✓ OK' if bridge_ok else '✗ FAILED'}")
    print(f"  ESP-01:  {'✓ OK' if esp_ok else '✗ FAILED'}")
    print(f"=" * 50)
    
    if not bridge_ok:
        print(f"\n1. Start the TCP-WebSocket bridge:")
        print(f"   python tcp_websocket_bridge.py")
    
    if not esp_ok:
        print(f"\n2. Troubleshoot ESP-01:")
        print(f"   • Verify STM32 is powered on")
        print(f"   • Check LiDAR is running (check USB Serial Monitor)")
        print(f"   • Verify WiFi SSID 'STM32_LIDAR_MAP' is broadcasting")
        print(f"   • Connect to WiFi network and try this diagnostic again")
    
    if bridge_ok and esp_ok:
        print(f"\n✓ All systems operational!")
        print(f"  • Refresh your web app")
        print(f"  • Data should start flowing")

if __name__ == "__main__":
    main()
