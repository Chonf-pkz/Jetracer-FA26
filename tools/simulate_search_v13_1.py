"""The 48 cases of simulate_search_v13.py with the V13.1 guide in place of V13.

    python tools/simulate_search_v13_1.py --runs 8 --first 8 [--cases ...] [--csv OUT]
"""
import simulate_search_v13 as base


def one(job):
    import jet5_v13_world as world
    from runtime.jet5_lane_v13_1 import Jet5LaneAssistV13_1
    world.Jet5LaneAssistV13 = Jet5LaneAssistV13_1
    return base_one(job)


base_one = base.one
if __name__ == "__main__":
    base.one = one
    base.main()
