"""Identify physical wheel positions from hand-turned encoders while drive is stopped."""
import math
import time

CORNERS = (("FL", "左前"), ("FR", "右前"), ("RL", "左后"), ("RR", "右后"))


def speeds(row):
    if not row.startswith("STATE "):
        return None
    fields = dict(item.split("=", 1) for item in row.split()[1:] if "=" in item)
    if fields.get("active") != "0" or fields.get("cmd") != "0,0,0" or fields.get("t") != "0,0,0,0":
        raise RuntimeError("Expected all four drive targets to be zero")
    values = tuple(map(float, fields["speed"].split(",")))
    if len(values) != 4 or not all(map(math.isfinite, values)):
        raise ValueError("Invalid four-wheel encoder sample")
    return values


def identify(samples):
    if len(samples) < 3:
        return None
    travel = [sum(abs(v) for v in column) for column in zip(*samples)]
    port = max(range(4), key=travel.__getitem__)
    total = travel[port]
    net = sum(frame[port] for frame in samples)
    if total < 40 or total < .85 * sum(travel) or abs(net) < .8 * total:
        return None
    return port + 1, 1 if net > 0 else -1


def main():
    from bridge import Board, find_port
    port = find_port()
    board = Board(port)
    try:
        print(board.identity, flush=True)
        print("手动转整个轮毂，让轮子上沿向车头走约 2 秒，再完全停住约 2 秒。", flush=True)
        result = {}
        for corner, label in CORNERS:
            print(f"WAIT {corner}  请只转{label}轮", flush=True)
            deadline = time.monotonic() + 300
            samples = []
            quiet = 0
            while time.monotonic() < deadline:
                for row in board.lines(.4):
                    values = speeds(row)
                    if values is None:
                        continue
                    level = max(map(abs, values))
                    if level > 5:
                        samples.append(values)
                        quiet = 0
                    elif samples and level < 3:
                        quiet += 1
                    if not samples or quiet < 4:
                        continue
                    wheel = identify(samples)
                    if wheel and wheel[0] not in {entry[0] for entry in result.values()}:
                        result[corner] = wheel
                        print(f"FOUND {corner} M{wheel[0]} sign={wheel[1]:+d} samples={len(samples)}", flush=True)
                        break
                    print(f"REPEAT {corner}  请再单独向前转一次{label}轮，保持同一方向", flush=True)
                    samples.clear()
                    quiet = 0
                if corner in result:
                    break
            else:
                raise SystemExit(f"未取得{label}轮的独立手转信号")
        print("MAP " + " ".join(f"{name}=M{p}:{sign:+d}" for name,(p,sign) in result.items()), flush=True)
    finally:
        board.close()


if __name__ == "__main__":
    main()
