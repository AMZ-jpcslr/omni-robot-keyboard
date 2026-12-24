import network
import socket
from machine import Pin, UART

led = Pin("LED", Pin.OUT)
uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1))

current_cmd = "S"

ap = network.WLAN(network.AP_IF)
ap.config(ssid="PicoCar", password="password123")
ap.active(True)
while not ap.active():
    pass

def web_page():
    return """<!DOCTYPE html>
<html>
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <link rel="icon" href="data:,">
</head>
<body style="text-align:center; font-family:sans-serif; margin-top:30px;">
  <h2>2輪ロボット 無線操作</h2>
  <p><a href="/?cmd=F"><button style="font-size:24px; padding:15px 30px;">↑ 前進</button></a></p>
  <p>
    <a href="/?cmd=L"><button style="font-size:24px; padding:15px 25px;">↺ 左旋回</button></a>
    <a href="/?cmd=S"><button style="font-size:24px; padding:15px 25px; background:#ffcccc;">■ 停止</button></a>
    <a href="/?cmd=R"><button style="font-size:24px; padding:15px 25px;">↻ 右旋回</button></a>
  </p>
  <p><a href="/?cmd=B"><button style="font-size:24px; padding:15px 30px;">↓ 後退</button></a></p>
</body>
</html>"""

s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
s.bind(('', 80))
s.listen(5)
s.settimeout(0.1)

while True:
    uart.write(current_cmd.encode())
    try:
        conn, addr = s.accept()
        conn.settimeout(0.5)
        request = conn.recv(1024).decode()

        for cmd in ("F", "B", "L", "R", "S"):
            if f"/?cmd={cmd}" in request:
                current_cmd = cmd
                led.value(0 if cmd == "S" else 1)
                break

        conn.send("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n")
        conn.sendall(web_page())
        conn.close()
    except Exception:
        try:
            conn.close()
        except Exception:
            pass