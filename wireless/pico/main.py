"""Pico 2 WH / MicroPython。PCの新しい指令だけをUNOに渡す。"""

import binascii
import network
import os
import select
import socket
import time
from machine import Pin, UART

import config
from protocol import Bridge, PORT, serial_frame

uart = UART(0, baudrate=9600, tx=Pin(0), rx=Pin(1), timeout=0, timeout_char=2)
led = Pin("LED", Pin.OUT)


def exchange(seq, direction, speed):
    led.off()
    if uart.any():
        uart.read()
    request = serial_frame(0xA5, seq, direction, speed)
    expected = serial_frame(0x5A, seq, direction, speed)
    start = time.ticks_ms()
    if uart.write(request) != len(request):
        return False
    reply = b""
    while time.ticks_diff(time.ticks_ms(), start) < 35:
        if uart.any():
            reply += uart.read(6 - len(reply)) or b""
            if len(reply) == 6:
                if reply == expected and direction != b"S":
                    led.on()
                return reply == expected
        time.sleep_ms(1)
    return False


def run():
    key = binascii.unhexlify(config.KEY_HEX)
    if len(key) != 32 or len(config.PASSWORD) < 12:
        raise ValueError("Check config.py")
    bridge = Bridge(key, exchange, os.urandom, time.ticks_ms, time.ticks_diff)
    bridge.halt()
    wlan = network.WLAN(network.AP_IF if config.CREATE_AP else network.STA_IF)
    if config.CREATE_AP:
        wlan.config(ssid=config.SSID, password=config.PASSWORD)
    wlan.active(True)
    if not config.CREATE_AP:
        wlan.connect(config.SSID, config.PASSWORD)
        while not wlan.isconnected():
            time.sleep_ms(200)
    print("Pico IP", wlan.ifconfig()[0])
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", PORT))
    poller = select.poll()
    poller.register(sock, select.POLLIN)
    try:
        while True:
            bridge.poll()
            if poller.poll(10):
                data, peer = sock.recvfrom(128)
                reply = bridge.handle(data)
                if reply is not None:
                    sock.sendto(reply, peer)
    finally:
        led.off()
        sock.close()
        bridge.halt()


while True:
    try:
        run()
    except Exception as error:
        print("Pico link stopped:", error)
        led.off()
        time.sleep_ms(1000)
