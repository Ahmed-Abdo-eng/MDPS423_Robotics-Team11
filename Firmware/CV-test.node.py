import json
import socket

def send_target(x, y, z, psi=0.0, host="127.0.0.1", port=5005):
    with socket.create_connection((host, port)) as s:
        s.sendall((json.dumps({"x": x, "y": y, "z": z, "psi": psi}) + "\n").encode())
        return json.loads(s.makefile().readline())

if __name__ == "__main__":
    print(send_target(0, 200.0, 90.0, 0.0))