#!/usr/bin/env python3
"""Shorten the redundant, stationary prefix of a paired Quest return."""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from auto_research_teleop import sha256
from nero_research_round import ENDPOINT_DWELL_S
from quest_bimanual_preview import plan_inputs, preflight
from quest_bimanual_scope import plan_wrist_scopes
from quest_episode import CHANNELS, document


def compact(plan, source, reserve_s):
    limits, _, manifests, _, transforms, forward, old = plan_inputs(plan, require_current_hold=False)
    period = plan['control_period_s']
    if not math.isfinite(reserve_s) or reserve_s < .12:
        raise ValueError('retain at least 120 ms of stationary return targets')
    motion = np.logical_or.reduce([np.any(old[arm][forward:] != old[arm][forward-1], axis=1)
                                   for arm in CHANNELS])
    first = np.flatnonzero(motion)
    if not first.size:
        raise ValueError('the planned return contains no motion')
    unchanged = int(first[0])
    retained = math.ceil(reserve_s / period)
    if unchanged <= retained:
        raise ValueError('no redundant paired return targets beyond the requested reserve')

    # Keep the common forward dwell, route join, and every moving step verbatim.
    omitted = unchanged - retained
    routes = {arm: np.concatenate((old[arm][:forward+retained], old[arm][forward+unchanged:]))
              for arm in CHANNELS}
    _, _, clearance = preflight(manifests, limits, routes, transforms, False, lambda: False)
    return dict(
        plan,
        return_rad={arm: routes[arm][forward-1:].tolist() for arm in CHANNELS},
        modeled_peer_clearance_lower_mm=clearance,
        return_timing_comparison=dict(
            baseline=dict(path=str(source.resolve()), sha256=sha256(source)),
            omitted_identical_paired_ticks=omitted,
            forward_dwell_s=plan['dwell_ticks']*period,
            retained_stationary_return_s=retained*period,
            first_return_motion_after_join_s=dict(baseline=(unchanged+1)*period, candidate=(retained+1)*period),
            duration_s=dict(baseline=(len(old['can1'])-1)*period, candidate=(len(routes['can1'])-1)*period),
        ),
    )


def compact_independent(plan, source, reserve_s, *, trim_intermediate=False):
    if plan.get('analysis_only') is not True or plan.get('zero_motion_only') is not True:
        raise ValueError('independent returns require a full-route analysis with independent-phase clearance')
    if not math.isfinite(reserve_s) or reserve_s < .12:
        raise ValueError('retain at least 120 ms of stationary return targets')
    limits, _, manifests, _, transforms, forward, old = plan_inputs(
        plan, require_current_hold=False, allow_analysis_only=True)
    period = plan['control_period_s']
    retained = math.ceil(reserve_s / period)
    legs, clock = {}, {}
    for arm in CHANNELS:
        leg = old[arm][forward-1:]
        motion = np.flatnonzero(np.any(leg != leg[0], axis=1))
        if not motion.size:
            raise ValueError(f'{arm}: the planned return contains no motion')
        first = int(motion[0])
        removed = max(0, first - 1 - retained)
        legs[arm] = leg[removed:]
        clock[arm] = dict(omitted_identical_ticks=removed, first_changed_target_s=(first-removed)*period,
                          baseline_first_changed_target_s=first*period)
        if trim_intermediate:
            leg = legs[arm]
            indices = np.arange(len(leg))
            starts = np.maximum.accumulate(np.where(np.r_[True,np.any(leg[1:]!=leg[:-1],axis=1)],indices,0))
            intermediate = (starts>0) & (starts<starts[-1])
            dwell_ticks = math.ceil(max(ENDPOINT_DWELL_S,reserve_s)/period)
            keep = ~intermediate | (indices-starts<=dwell_ticks)
            legs[arm] = leg[keep]
            clock[arm]['omitted_intermediate_hold_ticks'] = int(np.count_nonzero(~keep))
    if all(len(leg)==len(old[arm])-forward+1 for arm,leg in legs.items()):
        raise ValueError('no redundant stationary return targets beyond the requested reserve')

    count = max(map(len,legs.values()))
    for arm,leg in legs.items():
        # Preserve each moving target and its interval, keeping the early arm at its verified origin target.
        padding = count-len(leg)
        legs[arm] = np.concatenate((leg,np.repeat(leg[-1:],padding,axis=0)))
        clock[arm]['extra_origin_hold_ticks'] = padding
    routes = {arm:np.concatenate((old[arm][:forward],legs[arm][1:])) for arm in CHANNELS}
    scope = plan_wrist_scopes(plan)
    scope_args = {'wrist_scopes':scope} if scope else {}
    _, _, clearance = preflight(manifests, limits, routes, transforms, True, lambda: False,
                                full_route_analysis=True, **scope_args)
    return dict(plan,return_rad={arm:leg.tolist() for arm,leg in legs.items()},
                independent_phase_clearance_lower_mm=clearance,
                return_timing_comparison=dict(baseline=dict(path=str(source.resolve()),sha256=sha256(source)),
                                              forward_dwell_s=plan['dwell_ticks']*period,
                                              arms=clock,baseline_return_s=(len(old['can1'])-forward)*period,
                                              candidate_return_s=(count-1)*period))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan', type=Path)
    parser.add_argument('--reserve-s', type=float, default=.12)
    parser.add_argument('--independent-holds', action='store_true',
                        help='reorder each full-route return’s exact stationary targets within independent mesh clearance')
    parser.add_argument('--trim-intermediate-holds', action='store_true',
                        help='also shorten intermediate exact holds while retaining at least the endpoint dwell duration')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('use a new output file')
    if args.trim_intermediate_holds and not args.independent_holds:
        parser.error('--trim-intermediate-holds requires --independent-holds')
    try:
        plan = json.loads(args.plan.read_text())
        candidate = (compact_independent(plan,args.plan,args.reserve_s,trim_intermediate=args.trim_intermediate_holds)
                     if args.independent_holds else compact(plan,args.plan,args.reserve_s))
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(2, f'{error}\n')
    document(args.output, candidate)
    print(args.output.resolve())


if __name__ == '__main__':
    main()
