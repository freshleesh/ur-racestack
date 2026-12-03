# stack/

Data racestack reads at run and test time, copied from the original Python stacks (2026-12-03) so this repository
needs no other checkout: `stack_master/` (track maps, vehicle / planner / controller config, launch files) and
`state_machine/config/` and `TODO/system_identification/steering_lookup/cfg/` (steering tables) from HMCL-UNIST/unicorn-racing-stack (8ce1ea5); `creating_autonomous_car/.../local_planning.yaml`
from creating_autonomous_car. `baseline/gen_*_fixtures.py` still need those stacks: they re-run the Python code to
regenerate the committed fixtures.
