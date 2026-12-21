# collect.py - thu du lieu cam bien mau TCS3200 tu ESP32 de huan luyen
# Chay: python collect.py      (nho DONG Serial Monitor truoc)
import csv, sys, time
import serial
import serial.tools.list_ports

PORT    = "COM6"        # <-- doi cho dung may (xem Device Manager)
BAUD    = 9600
CLASSES = ["do", "xanhla", "xanhduong", "vang", "nen"]   # nhan: viet lien, khong dau
SAMPLES = 100           # so mau moi lan thu
ROUNDS  = 3             # so vong; moi vong doi vi tri / khoang cach vat mot chut
OUT     = "data.csv"


def open_port():
    try:
        return serial.Serial(PORT, BAUD, timeout=1)
    except serial.SerialException as e:
        print(f"Khong mo duoc {PORT}: {e}")
        print("Cac cong dang co:", [p.device for p in serial.tools.list_ports.comports()])
        print("Sua PORT trong collect.py, va dam bao Serial Monitor da dong.")
        sys.exit(1)


def wait_boot(ser):
    # Mo cong se reset ESP32; cho no khoi dong xong (co the toi ~20 giay do ket noi WiFi)
    print("Cho ESP32 khoi dong (toi da 40 giay)...")
    end = time.time() + 40
    while time.time() < end:
        line = ser.readline().decode(errors="ignore").strip()
        if "Web server da chay" in line:
            break
    time.sleep(0.5)
    ser.reset_input_buffer()


def collect(ser, label, n):
    ser.reset_input_buffer()
    ser.write(f"D {label} {n}\n".encode())
    rows, end = [], time.time() + 90
    while time.time() < end:
        line = ser.readline().decode(errors="ignore").strip()
        if line.startswith("DATA,"):
            rows.append(line.split(",")[1:])
        elif line == "END":
            break
    return rows


def main():
    ser = open_port()
    wait_boot(ser)
    total = 0
    with open(OUT, "a", newline="") as f:
        w = csv.writer(f)
        for rnd in range(1, ROUNDS + 1):
            for label in CLASSES:
                ans = input(f"[Vong {rnd}/{ROUNDS}] Dat '{label}' truoc cam bien roi Enter "
                            f"(s = bo qua, q = thoat): ").strip().lower()
                if ans == "q":
                    print(f"Xong. Tong {total} mau trong {OUT}")
                    return
                if ans == "s":
                    continue
                rows = collect(ser, label, SAMPLES)
                if not rows:
                    print("  Khong nhan duoc mau nao: kiem tra day, cong COM, Serial Monitor da dong chua")
                    continue
                bad = sum(1 for r in rows if "30000" in r[1:])
                vals = [[int(v) for v in r[1:]] for r in rows]
                mean = [sum(c) // len(c) for c in zip(*vals)]
                print(f"  Them {len(rows)} mau '{label}' | TB R,G,B,C = {mean} | het gio: {bad}")
                if bad > len(rows) // 2:
                    print("  CANH BAO: nhieu mau het thoi gian -> cam bien khong nhan xung (xem day OUT, OE, S0, S1)")
                w.writerows(rows)
                f.flush()
                total += len(rows)
    print(f"Xong. Tong {total} mau trong {OUT}")


if __name__ == "__main__":
    main()
