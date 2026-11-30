import socket
import random
import re

HOST = "127.0.0.1"
PORT = 5000

line_re = re.compile(r"(\d+)\s+\((-?\d+),\s*(-?\d+),\s*(-?\d+)\)")

with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((HOST, PORT))
    s.listen()

    print("Listening on", HOST, PORT)

    conn, addr = s.accept()
    with conn:
        print("Connected:", addr)

        data = ""
        while True:
            chunk = conn.recv(1024).decode()
            if not chunk:
                break
            data += chunk
            if "END\n" in data:
                break

        print("Received:\n", data)

        motions = []
        for line in data.splitlines():
            m = line_re.match(line)
            if m:
                cid = int(m.group(1))
                pos = (int(m.group(2)), int(m.group(3)), int(m.group(4)))
                motions.append((cid, pos))

        if not motions:
            print("No motions received!")
            conn.sendall(b"CHOOSE -1\n")
        else:
            chosen = random.choice(motions)
            cid, pos = chosen
            print(f"Choosing connector {cid} at pos {pos}")
            conn.sendall(f"CHOOSE {cid}\n".encode())
