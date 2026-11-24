"""Client for the `rl_env` example (a subprocess speaking a small binary protocol)."""
import struct, subprocess
import numpy as np

N_OBS = 110
_REPLY = struct.Struct("<" + "f" * N_OBS + "fBfBB")


class RlEnv:
    def __init__(self, exe, tracks, cwd):
        self.p = subprocess.Popen([exe] + list(tracks), stdin=subprocess.PIPE, stdout=subprocess.PIPE, cwd=cwd)
        self.n_tracks = len(tracks)

    def _read(self):
        b = self.p.stdout.read(_REPLY.size)
        if len(b) != _REPLY.size:
            raise RuntimeError("rl_env closed")
        v = _REPLY.unpack(b)
        obs = np.array(v[:N_OBS], dtype=np.float32)
        r, done, prog, crashed, lap = v[N_OBS:]
        return obs, r, bool(done), {"progress": prog, "crashed": bool(crashed), "lap": bool(lap)}

    def reset(self, track, seed):
        self.p.stdin.write(b"R" + struct.pack("<IQ", track % self.n_tracks, seed)); self.p.stdin.flush()
        return self._read()[0]

    def step(self, a):
        self.p.stdin.write(b"S" + struct.pack("<ff", float(a[0]), float(a[1]))); self.p.stdin.flush()
        return self._read()

    def close(self):
        try:
            self.p.stdin.close(); self.p.wait(timeout=5)
        except Exception:
            self.p.kill()
