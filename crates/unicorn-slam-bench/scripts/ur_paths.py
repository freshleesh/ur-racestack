"""Where the evaluation scripts find data that is not in this repository.

Each location is an environment variable with a default inside the repository. On a machine
that keeps the data elsewhere, set the variables, or put them in `scripts/paths.local.env`
(KEY=value lines, ignored by git) and this module reads that file.

    UR_REAL1111_RAW   raw real-car runs of the 1111 dataset (<run>.npz)   default data/real_1111/raw
    UR_RESULTS        results folder of the localization study            default results
    UR_STACK          checkout of HMCL-UNIST/unicorn-racing-stack           default ../unicorn-racing-stack
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))


def _load_local_env(path=os.path.join(HERE, 'paths.local.env')):
    if not os.path.exists(path):
        return
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#') or '=' not in line:
                continue
            key, value = line.split('=', 1)
            os.environ.setdefault(key.strip(), os.path.expanduser(value.strip().strip('"\'')))


_load_local_env()

REAL1111_RAW = os.environ.get('UR_REAL1111_RAW', os.path.join(REPO, 'data', 'real_1111', 'raw'))
RESULTS = os.environ.get('UR_RESULTS', os.path.join(REPO, 'results'))
STACK = os.environ.get('UR_STACK', os.path.join(REPO, '..', 'unicorn-racing-stack'))
