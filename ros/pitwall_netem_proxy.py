#!/usr/bin/env python3
"""Userspace "bad WiFi" between a UR Pitwall viewer and the car's pitwall_bridge.

The images have no `tc`/netem and the host needs no root for this: a TCP relay that adds
one-way delay with jitter, caps the car->viewer bandwidth, and drops the link for a while
at intervals (WiFi dropout: nothing passes, TCP backs up). Reading the car side only as
fast as the cap allows is what makes the bridge's latest-wins slots drop frames, exactly
as a slow radio link would.

  ros/pitwall_netem_proxy.py --listen 127.0.0.1:7401 --target 192.168.1.20:7400 \
      --delay-ms 80 --jitter-ms 30 --rate-kbps 400 --outage-every 30 --outage-s 2
  ur-pitwall --connect 127.0.0.1:7401
"""
import argparse
import asyncio
import random
import time


def parse_addr(s):
    host, port = s.rsplit(":", 1)
    return host, int(port)


async def pipe(reader, writer, a, name, throttle):
    """Copies reader -> writer with delay/jitter, optional bandwidth cap and outages."""
    q = asyncio.Queue()
    budget_t = time.monotonic()

    async def sender():
        while True:
            due, data = await q.get()
            if data is None:
                break
            wait = due - time.monotonic()
            if wait > 0:
                await asyncio.sleep(wait)
            writer.write(data)
            await writer.drain()
        writer.close()

    task = asyncio.create_task(sender())
    try:
        while True:
            now = time.monotonic()
            if a.outage_every > 0:
                phase = (now - START) % a.outage_every
                if phase > a.outage_every - a.outage_s:
                    await asyncio.sleep(a.outage_every - phase)
                    continue
            chunk = 4096
            data = await reader.read(chunk)
            if not data:
                break
            if throttle and a.rate_kbps > 0:
                # Token bucket in time: this chunk may leave no earlier than budget_t.
                budget_t = max(budget_t, now) + len(data) / (a.rate_kbps * 1000 / 8)
                lag = budget_t - time.monotonic()
                if lag > 0:
                    await asyncio.sleep(lag)
            delay = max(0.0, (a.delay_ms + random.uniform(-a.jitter_ms, a.jitter_ms)) / 1000)
            await q.put((time.monotonic() + delay, data))
    except (ConnectionError, OSError):
        pass
    await q.put((0, None))
    await task


async def handle(cr, cw, a):
    try:
        sr, sw = await asyncio.open_connection(*parse_addr(a.target))
    except OSError as e:
        print(f"[netem] cannot reach {a.target}: {e}", flush=True)
        cw.close()
        return
    print(f"[netem] viewer {cw.get_extra_info('peername')} <-> car {a.target}", flush=True)
    await asyncio.gather(pipe(sr, cw, a, "car->viewer", True), pipe(cr, sw, a, "viewer->car", False))
    print("[netem] connection closed", flush=True)


async def main():
    p = argparse.ArgumentParser()
    p.add_argument("--listen", default="127.0.0.1:7401")
    p.add_argument("--target", required=True)
    p.add_argument("--delay-ms", type=float, default=80)
    p.add_argument("--jitter-ms", type=float, default=30)
    p.add_argument("--rate-kbps", type=float, default=400, help="car->viewer cap in kbit/s (0 = none)")
    p.add_argument("--outage-every", type=float, default=30, help="seconds between outages (0 = none)")
    p.add_argument("--outage-s", type=float, default=2)
    a = p.parse_args()
    host, port = parse_addr(a.listen)
    srv = await asyncio.start_server(lambda r, w: handle(r, w, a), host, port)
    print(f"[netem] {a.listen} -> {a.target}: delay {a.delay_ms}±{a.jitter_ms} ms, "
          f"cap {a.rate_kbps} kbit/s, outage {a.outage_s} s every {a.outage_every} s", flush=True)
    async with srv:
        await srv.serve_forever()


START = time.monotonic()
if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
