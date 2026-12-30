"""Ground delivery decisions and session history, independent of files and transport."""

from types import MappingProxyType
from typing import Literal, NamedTuple


def _copy_json(value):
    """Detach nested containers when an upload summary crosses the history boundary."""
    if isinstance(value, dict):
        return {key: _copy_json(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_copy_json(item) for item in value]
    return value


class DeliveryChoice(NamedTuple):
    """One decision about records belonging to a single ended session."""

    action: Literal['wait', 'assemble', 'complete', 'fallback', 'rebuild', 'fail']
    record: dict | None = None
    fragments: list[dict] | None = None
    error: str = ''


def recording_pending(records):
    """A live writer or a queued validation can still produce a playable file."""
    return any(row['state'] in {'recording', 'processing'} for row in records)


def choose_live(live, playable):
    """Prefer a playable assembly, attempting a merge only once per session."""
    if not playable:
        return DeliveryChoice('fallback')
    assembled = [row for row in live if row['metadata'].get('assembled')]
    if len(playable) > 1 and not assembled:
        return DeliveryChoice('assemble', fragments=playable)
    chosen = max(playable, key=lambda row: (
        bool(row['metadata'].get('assembled')), row['metadata'].get('duration', 0)))
    return DeliveryChoice('complete', record=chosen)


def choose_rebuilt(rebuilt, ready):
    """Resolve an existing rebuild attempt before considering another original."""
    if ready:
        return DeliveryChoice('complete', record=ready[-1])
    if recording_pending(rebuilt):
        return DeliveryChoice('wait')
    return DeliveryChoice('fail', error=rebuilt[-1].get('error') or '原片处理失败，需要人工处理')


def choose_original(originals, uploads, session_id):
    """Use the newest local original, otherwise consider this session's video uploads."""
    if originals:
        return DeliveryChoice('rebuild', record=originals[-1])
    videos = [row for row in uploads if row.get('session_id') == session_id and row.get('kind') == 'video']
    stopped = next((row for row in videos if row.get('state') in {'needs_attention', 'failed'}), None)
    if stopped:
        return DeliveryChoice('fail', error=_copy_json(stopped.get('error')) or '机载原片无法交付，需要人工处理')
    if any(row.get('cache_state') in {'missing', 'deleted'} for row in videos):
        return DeliveryChoice('fail', error='两端均无可用原片，也无可播放地面录像')
    return DeliveryChoice('wait')


def _key(delivery):
    """Unbound failures retain any known ID until the first matching notice arrives."""
    identity = delivery['aircraft_id'], delivery['session_id']
    if all(identity):
        return identity
    key = str(identity[0]), str(identity[1]), str(delivery['source_id']), str(delivery['mission_sequence'])
    generation = delivery.get('lease_generation', 0)
    return (*key, str(generation)) if generation else key


def _has_mission(source, ticket):
    """Ticket zero is shared by automatic recordings before mission binding."""
    return bool(source) and str(ticket).isdecimal() and int(ticket) > 0


def accepts_grant(current, source, generation):
    """A recording can be bound late, but it cannot move to another grant."""
    previous = current.get('lease_generation', 0)
    return (not current.get('mission_sequence') or not (previous or generation)
            or (previous == generation and current.get('source_id') == source))


def mission_fields(value):
    """Copy one task identity atomically. Unbound notices cannot erase a later binding."""
    source, ticket = value.get('source_id'), value.get('mission_sequence', 0)
    generation = value.get('lease_generation', 0)
    if type(generation) is not int or not 0 <= generation < 2**64:
        raise ValueError('任务持权代次无效')
    if not _has_mission(source, ticket):
        if generation:
            raise ValueError('任务持权代次需要来源及非零任务号')
        return {}
    fields = dict(source_id=source, mission_sequence=ticket)
    if generation:
        fields['lease_generation'] = generation
    return fields


def _same_mission(item, payload):
    """The generation is part of the identity even if the source and ticket are reused."""
    return (item.get('source_id') == payload.get('source_id')
            and str(item.get('mission_sequence')) == str(payload.get('mission_sequence'))
            and item.get('lease_generation', 0) == payload.get('lease_generation', 0))


def matches_delivery(metadata, delivery):
    """Keep legacy selection rules only when both sides predate mission grants."""
    return (not (metadata.get('lease_generation') or delivery.get('lease_generation'))
            or _same_mission(metadata, delivery))


def can_bind_recording(current, notice):
    """An unbound fragment needs the exact start carried by the aircraft throughout this recording."""
    if matches_delivery(current, notice):
        return True
    if not notice.get('lease_generation') or not accepts_grant(
            current, notice.get('source_id'), notice['lease_generation']):
        return False
    # A new waypoint submission can replace the previous one within the same recording.
    previous, incoming = current.get('mission_sequence', 0), notice.get('mission_sequence')
    start = current.get('started_at')
    return (type(start) in (int, float) and start > 0 and start == notice.get('started_at')
            and type(previous) is int and type(incoming) is int and incoming > previous)


def accepts_notice(current, notice):
    """Unbound start and end events cannot rely on a potentially reused session name alone."""
    if not current.get('session_id'):
        return True
    if notice.get('mission_sequence'):
        return can_bind_recording(current, notice)
    start = current.get('started_at')
    if current.get('lease_generation') or (start and notice.get('started_at')):
        return type(start) in (int, float) and start > 0 and start == notice.get('started_at')
    return True


class DeliveryLedger:
    """Own delivery transitions keyed by aircraft and session, including earlier failures."""

    def __init__(self):
        self._ended = set()
        self._entries = {}

    def restore(self, catalog):
        """Replay persisted decisions in order, yielding each session that needs stopping."""
        for session in catalog.values():
            identity = session['aircraft_id'], session['session_id']
            if all(identity):
                self._ended.add(identity)
            if session.get('delivery'):
                delivery = dict(session['delivery'])
                self._entries[_key(delivery)] = delivery
                if delivery['state'] == 'failed' and all(identity):
                    yield identity
        # Older catalogs could retain both a pending failure and its resolved session.
        for delivery in tuple(self._entries.values()):
            if delivery['state'] == 'failed' and delivery['aircraft_id'] and delivery['session_id']:
                self._claim_pending_failure(delivery)

    def catalog(self):
        """Keep the existing JSON keys. Active sessions may resume notices after restart."""
        catalog = {f'{aircraft}/{session}': dict(aircraft_id=aircraft, session_id=session)
                   for aircraft, session in self._ended}
        for key, item in self._entries.items():
            if item.get('ended_at') or item['state'] in {'ready', 'failed'}:
                prefix = 'mission-grant:' if len(key) == 5 else 'mission:'
                name = '/'.join(key) if len(key) == 2 else prefix + ':'.join(key)
                catalog[name] = dict(aircraft_id=item['aircraft_id'], session_id=item['session_id'],
                                     delivery=dict(item))
        return catalog

    def _claim_pending_failure(self, delivery):
        """Consume matching partial identities once, preferring an aircraft-specific report."""
        if not _has_mission(delivery.get('source_id'), delivery.get('mission_sequence')):
            return None
        pending = None
        for aircraft, session in ((delivery['aircraft_id'], ''), ('', delivery['session_id']), ('', '')):
            key = _key(dict(delivery, aircraft_id=aircraft, session_id=session))
            match = self._entries.pop(key, None)
            if match and not pending:
                pending = match
        return pending

    def receive(self, identity, payload):
        """Bind a notice and return a failure to apply before any recording can begin."""
        aircraft, session = identity
        binding = mission_fields(payload)
        delivery = self._entries.setdefault(identity, dict(
            aircraft_id=aircraft, session_id=session, source_id=payload.get('source_id', ''),
            mission_sequence=payload.get('mission_sequence', 0), state='waiting', error='',
            ended_at=None, record_id=''))
        delivery.update(binding)
        if payload.get('started_at'):
            delivery.setdefault('started_at', payload['started_at'])
        if payload.get('landed_at') and not delivery.get('landed_at'):
            # Recording may stop before landing. Only landing starts the delivery deadline.
            delivery['landed_at'] = float(payload['landed_at'])
        pending = self._claim_pending_failure(delivery)
        if delivery['state'] == 'failed' or (pending and delivery['state'] != 'ready'):
            return dict(delivery, error=(pending or delivery)['error'])
        return None

    def _failure_target(self, identity, payload, now):
        """Resolve one session or retain the failure until its first matching notice."""
        aircraft, session = identity
        source = payload.get('source_id', '')
        ticket = payload.get('mission_sequence', 0)
        binding = mission_fields(payload)
        if not (aircraft and session):
            if not _has_mission(source, ticket):
                raise ValueError('交付失败缺少飞机及会话，或来源及非零任务号')
            matches = [item for item in self._entries.values()
                       if item['aircraft_id'] and item['session_id']
                       and (not aircraft or item['aircraft_id'] == aircraft)
                       and (not session or item['session_id'] == session)
                       and _same_mission(item, payload)]
            if len(matches) > 1:
                raise ValueError('交付失败匹配到多个录像，请指定飞机和会话')
            if matches:
                return matches[0]
        elif identity in self._entries and (
                (binding and not _same_mission(self._entries[identity], payload))
                or (payload.get('action') == 'fail' and self._entries[identity].get('lease_generation'))):
            # A local session-only failure is valid. A GUI failure naming a task must match it.
            raise ValueError('交付失败与当前录像的任务身份不一致')
        item = dict(aircraft_id=aircraft, session_id=session, source_id=source,
                    mission_sequence=ticket, ended_at=now, record_id='')
        item.update(binding)
        return self._entries.setdefault(_key(item), item)

    def fail(self, identity, payload, now):
        """Keep a ready selection or the first terminal error, reporting only new failures."""
        item = self._failure_target(identity, payload, now)
        if item.get('state') == 'ready':
            return dict(item), False
        changed = item.get('state') != 'failed'
        if changed:
            item.update(state='failed', error=str(payload.get('error') or '视频交付已终止'))
        if item['aircraft_id'] and item['session_id']:
            self._claim_pending_failure(item)
        return dict(item), changed

    def ended(self, identity):
        return identity in self._ended

    def close(self, identity):
        """Prevent a stale notice or a cancelled recording from reopening the session."""
        self._ended.add(identity)

    def finish(self, identity, metadata, now):
        """Close a recording and start local delivery without inferring a landing."""
        self.close(identity)
        delivery = self._entries.get(identity)
        if delivery is not None:
            delivery.update(mission_fields(metadata))
            if delivery.get('ended_at') is None:
                delivery['ended_at'] = now

    def failed(self, identity):
        return self._entries.get(identity, {}).get('state') == 'failed'

    def status(self, identity):
        item = self._entries.get(identity)
        return dict(item) if item else dict(state='waiting', error='')

    def inventory(self):
        return [dict(item) for item in self._entries.values()]

    def pending(self):
        """Observe in catalog order. Failure handling can consume another pending notice."""
        for item in tuple(self._entries.values()):
            if item['state'] not in {'ready', 'failed'} and item.get('ended_at') is not None:
                yield MappingProxyType(item)

    def request_original(self, identity):
        """Report whether the caller must save fallback before inspecting the rebuild."""
        delivery = self._entries[identity]
        if delivery['state'] == 'fallback':
            return False
        delivery.update(state='fallback', error='地面无可播放录像，请求机载原片')
        return True

    def await_upload(self, identity):
        delivery = self._entries[identity]
        if delivery.get('state') == 'uploading':
            return False
        delivery.update(state='uploading', error='等待录像上传公网 FTP')
        return True

    def complete(self, identity, record_id):
        self._entries[identity].update(state='ready', error='', record_id=record_id)


class UploadHistory:
    """Own the latest aircraft upload summaries and receiver-issued batch tokens."""

    def __init__(self):
        self._records = {}
        self._tokens = {}

    def authorize(self, aircraft, token):
        """Only a newly negotiated history transfer supersedes the previous token."""
        self._tokens[aircraft] = token

    def take_notice(self, aircraft, payload):
        """A full legacy snapshot replaces earlier batches and stays out of recording metadata."""
        if 'upload_records' not in payload:
            return payload
        notice = dict(payload)
        self._records[aircraft] = _copy_json(notice.pop('upload_records'))
        self._tokens.pop(aircraft, None)
        return notice

    def merge(self, aircraft, token, rows, component):
        """Validate ownership and identifiers in order before replacing the per-aircraft list."""
        if not token or token != self._tokens.get(aircraft):
            raise ValueError('上传记录批次已过期，请重新发送会话通知')
        # A missing fragment is not evidence of deletion. Publish only a validated batch.
        merged = {row['id']: row for row in self._records.get(aircraft, []) if row.get('id')}
        for row in rows:
            if (not isinstance(row, dict) or row.get('aircraft_id') != aircraft
                    or row.get('kind') not in ('image', 'photo', 'video')
                    or not isinstance(row.get('metadata'), dict)
                    or not all(isinstance(row.get(field), str) and row[field]
                               for field in ('id', 'session_id', 'state', 'cache_state'))):
                raise ValueError('上传记录内容或所属飞机无效')
            key = component(row['id'])
            session = component(row['session_id'])
            if key in merged and merged[key]['session_id'] != session:
                raise ValueError('上传记录所属会话不一致')
            # Already accepted rows are private. Only this fragment needs a new snapshot.
            merged[key] = _copy_json(row)
        self._records[aircraft] = list(merged.values())

    def original_choice(self, identity, originals, delivery=None):
        aircraft, session_id = identity
        uploads = (row for row in self._records.get(aircraft, [])
                   if delivery is None or matches_delivery(row.get('metadata') or {}, delivery))
        return choose_original(originals, uploads, session_id)

    def include_in(self, records):
        """Join the last known aircraft cache state to a local inventory snapshot."""
        known = {record['id']: record for record in records}
        for uploads in list(self._records.values()):
            for upload in uploads:
                if upload['id'] not in known:
                    records.append({**_copy_json(upload), 'variant': 'original', 'path': '', 'processed_path': '',
                                    'original_path': '', 'processed_size': 0})
                else:
                    known[upload['id']]['cache_state'] = _copy_json(upload['cache_state'])
                    known[upload['id']]['upload_state'] = _copy_json(upload['state'])
