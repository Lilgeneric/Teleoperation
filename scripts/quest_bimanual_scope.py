"""Resolve full paired routes against completed, scoped single-arm replays."""

import json
from pathlib import Path

from auto_research_teleop import sha256
from nero_research_round import Corridor, Limits, WRIST_RESEARCH_CLIPS, confirmed_workspace, workspace_scope
from nero_safe_teleop import vector7
from quest_episode import CHANNELS
from quest_research_batch import load_batch
from quest_swept_motion import qualified_clock


def archived_route_entries(plan):
    source = plan['original_screen']
    screen_path = Path(source['path'])
    if sha256(screen_path)!=source['sha256']:
        raise ValueError('full-route screen changed')
    screen = json.loads(screen_path.read_text())
    index = Path(screen['index'])
    if sha256(index)!=screen['index_sha256']:
        raise ValueError('archived route index changed')
    pair, = screen['pairs']
    entries = {row['clip']:row for row in json.loads(index.read_text())['clips']}
    result = {}
    for arm,clip in zip(CHANNELS,(pair['left'],pair['right']),strict=True):
        item = entries[clip]
        folder = Path(item['qualification'])
        if item['channel']!=arm or sha256(folder/'qualification.json')!=item['qualification_sha256']:
            raise ValueError(f'{arm}: archived directional limits changed')
        result[arm] = item
    return result


def archived_route_folders(plan):
    return {arm:Path(entry['qualification']) for arm,entry in archived_route_entries(plan).items()}


def confirmed_wrist_scope(entry, archived):
    arm,clip = entry['channel'],entry['clip']
    if (clip!=WRIST_RESEARCH_CLIPS.get(arm) or archived.get('source_clip_id')!=clip
            or 'joint_excursion_stop_deg' not in archived):
        raise ValueError(f'{arm}: independent wrist scope requires the archived L2/R2 route')
    events = Path(entry['events']).resolve()
    run = json.loads((events.parent.parent/'result.json').read_text())
    batch_dir = Path(run['batch'])
    batch,digest = load_batch(batch_dir)
    manifest = json.loads(events.with_name('manifest.json').read_text())
    used = Path(manifest['research_plan']).resolve()
    if (not entry['return_verified'] or not run['completed'] or not run['execute']
            or not manifest['research_return_verified'] or digest!=run['batch_sha256']
            or digest!=entry['batch_sha256']
            or used not in {(batch_dir/item['file']).resolve() for item in batch['plans']}):
        raise ValueError(f'{arm}: an exact, completed physical wrist scope is required')
    actual = json.loads(used.read_text())
    scope = workspace_scope(actual)
    if (scope!=workspace_scope(archived) or actual['start_q_rad']!=archived['start_q_rad']
            or actual['q_rad']!=archived['q_rad']):
        raise ValueError(f'{arm}: archived wrist limits or targets differ from the executed scope')
    confirmation = Path(manifest['research_workspace_confirmation'])
    confirmed_workspace(actual,used,json.loads(confirmation.read_text()))
    return dict(**scope,start_q_rad=actual['start_q_rad'],physical_batch_sha256=digest,
                confirmation_sha256=sha256(confirmation))


def plan_wrist_scopes(plan):
    """Recompute any per-arm limits from the paired plan's archived physical proof."""
    if 'wrist_scopes' not in plan:
        return {}
    if plan.get('analysis_only') is not True or plan.get('zero_motion_only') is not True:
        raise ValueError('independent wrist scopes require a full analysis plan and guarded qualification')
    original = {arm:confirmed_wrist_scope(entry,qualified_clock(Path(entry['qualification']))[0])
                for arm,entry in archived_route_entries(plan).items()}
    if original!=plan['wrist_scopes']:
        raise ValueError('paired wrist scopes differ from the archived operator confirmations')
    return original


def route_corridor(model, start, limits, wrist_scope=None):
    if wrist_scope is None:
        return Corridor(model,start,limits)
    match = Limits(**wrist_scope['limits'])
    corridor = Corridor(model,start,match,joint_stop_deg=wrist_scope['joint_excursion_stop_deg'])
    archive_start = vector7(wrist_scope['start_q_rad'])
    # Keep both the fresh HOLD and the physical qualification's origin inside the limits.
    corridor.centers.append((archive_start,model.pose(archive_start)))
    return corridor
