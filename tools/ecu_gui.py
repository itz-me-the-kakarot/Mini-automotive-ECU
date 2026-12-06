import re, queue, threading
import tkinter as tk
from tkinter import ttk
import serial

PORT, BAUD = "COM3", 115200
PAT = re.compile(r"(\w+) RPM=(\d+) T=(-?\d+)C V=([\d.]+)V FAN=(\d+)% INJ=(\d) F=([01]{5})")
FAULTS = ["Overtemp", "Undervolt", "Overvolt", "Sensor", "RPM loss"]
COL = {"OFF": "gray", "IGN": "#d4a000", "CRANK": "#d4a000",
       "RUN": "green", "LIMP": "orange", "FAULT": "red"}

ser = serial.Serial(PORT, BAUD, timeout=0.2)
q = queue.Queue()

def reader():
    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if line:
            q.put(line)
threading.Thread(target=reader, daemon=True).start()

root = tk.Tk()
root.title("Mini ECU")
state = tk.Label(root, text="OFF", font=("Arial", 32, "bold"), width=8, fg="gray")
state.grid(row=0, column=0, columnspan=3, pady=8)

bars = {}
def bar(row, name, mx):
    tk.Label(root, text=name, width=8, anchor="w").grid(row=row, column=0)
    pb = ttk.Progressbar(root, length=260, maximum=mx)
    pb.grid(row=row, column=1, padx=6, pady=3)
    val = tk.Label(root, width=10, anchor="w")
    val.grid(row=row, column=2)
    bars[name] = (pb, val)
bar(1, "RPM", 7000); bar(2, "Temp", 190); bar(3, "Battery", 180); bar(4, "Fan", 100)

lights = []
fr = tk.Frame(root); fr.grid(row=5, column=0, columnspan=3, pady=8)
for n in FAULTS:
    l = tk.Label(fr, text=n, width=10, bg="#ddd", relief="ridge")
    l.pack(side="left", padx=2); lights.append(l)

def send(cmd):
    ser.write((cmd + "\r").encode())
bf = tk.Frame(root); bf.grid(row=6, column=0, columnspan=3)
for c in ("DTC", "CLEAR", "STATUS"):
    tk.Button(bf, text=c, width=8, command=lambda c=c: send(c)).pack(side="left", padx=4)

log = tk.Text(root, height=10, width=64)
log.grid(row=7, column=0, columnspan=3, padx=6, pady=6)

def poll():
    while not q.empty():
        line = q.get()
        m = PAT.search(line)
        if m:
            s, rpm, t, v, fan, inj, f = m.groups()
            state.config(text=s, fg=COL.get(s, "black"))
            bars["RPM"][0]["value"] = int(rpm);          bars["RPM"][1].config(text=rpm + " rpm")
            bars["Temp"][0]["value"] = int(t) + 40;      bars["Temp"][1].config(text=t + " C")
            bars["Battery"][0]["value"] = float(v) * 10; bars["Battery"][1].config(text=v + " V")
            bars["Fan"][0]["value"] = int(fan);          bars["Fan"][1].config(text=fan + " %")
            for i, ch in enumerate(f):
                lights[i].config(bg="red" if ch == "1" else "#ddd")
        else:
            log.insert("end", line + "\n")
            log.see("end")
    root.after(50, poll)

poll()
root.mainloop()