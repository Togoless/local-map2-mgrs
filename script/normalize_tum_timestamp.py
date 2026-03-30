#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse

def normalize_tum_file(input_path, output_path):
    data = []

    with open(input_path, 'r') as f:
        for line in f:
            line = line.strip()

            # 跳过空行和注释
            if not line or line.startswith('#'):
                continue

            parts = line.split()
            if len(parts) < 8:
                continue

            try:
                timestamp = float(parts[0])
                values = list(map(float, parts[1:8]))
            except ValueError:
                continue

            data.append((timestamp, values))

    if len(data) == 0:
        print("❌ No valid data found.")
        return

    # 按时间排序（保险）
    data.sort(key=lambda x: x[0])

    t0 = data[0][0]
    print(f"First timestamp: {t0}")

    with open(output_path, 'w') as f:
        f.write("# normalized TUM trajectory\n")
        f.write("# timestamp tx ty tz qx qy qz qw\n")

        for ts, vals in data:
            ts_norm = ts - t0

            f.write(
                "{:.9f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f} {:.6f}\n".format(
                    ts_norm,
                    vals[0], vals[1], vals[2],
                    vals[3], vals[4], vals[5], vals[6]
                )
            )

    print(f"✅ Saved normalized file to: {output_path}")


def main():
    parser = argparse.ArgumentParser(
        description="Normalize TUM trajectory timestamps (subtract first timestamp)"
    )

    parser.add_argument("input", help="input TUM txt file")
    parser.add_argument("output", help="output normalized txt file")

    args = parser.parse_args()

    normalize_tum_file(args.input, args.output)


if __name__ == "__main__":
    main()