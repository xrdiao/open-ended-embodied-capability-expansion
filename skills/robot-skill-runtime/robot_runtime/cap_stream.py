"""Handle for an admitted or explicitly opted-in local capability stream."""
from threading import RLock
import time
import uuid

from .cap_types import Result, validate


class CapabilityStream:
    def __init__(self, session, name, event, sig):
        self.session, self.name, self.event, self.sig = session, name, event, sig
        self.stream_id = uuid.uuid4().hex
        self.lock = RLock()
        self.handle = self.final = None
        self.closed = False
        self.sequence = 0
        self.guard = None
        self.last_stamp = None

    def _watchdog(self, result):
        from .cap_dispatch import append
        append(self.session.workspace, dict(self.event, phase='watchdog', operation='watchdog',
                                           stream_id=self.stream_id, status=result.status,
                                           reason=result.reason, result_summary=result.value))

    def _operate(self, operation, callback, summary=None):
        from .cap_dispatch import append, finish
        self.sequence += 1
        event = dict(self.event, call_id=uuid.uuid4().hex, stream_id=self.stream_id,
                     operation=operation, sequence=self.sequence, invoked=False,
                     time_ns=time.time_ns(), params_summary=summary)
        tick = time.monotonic()
        append(self.session.workspace, dict(event, phase='start', status='unknown'))
        result = Result('unknown', reason='stream operation incomplete')
        try:
            result = callback(event)
            return result
        finally:
            from .cap_dispatch import _summary
            event['result_summary'] = _summary(result.value)
            finish(self.session.workspace, event, tick, result.status, result.reason)

    def step(self, observation):
        def run(event):
            if self.closed or self.final is not None:
                return Result('rejected', reason='stream is closed or ended; call close for the final result')
            if not self.session.same_binding(self.event):
                result = (self.guard.finish('protected', 'run binding changed') if self.guard
                          else Result('rejected', reason='run binding changed'))
                self.final = result
                return result
            if self.guard and (result := self.guard.check()) is not None:
                self.final = result
                return result
            try:
                validate(self.sig['observation'], observation)
                if self.guard:
                    stamp = observation.get('stamp_ns')
                    if (observation.get('epoch') != self.guard.goal['epoch'] or type(stamp) is not int
                            or self.last_stamp is not None and stamp <= self.last_stamp):
                        raise ValueError('motion requires matching epoch and increasing observation source stamps')
                    self.last_stamp = stamp
                event['invoked'] = True
                result = self.handle.step(observation)
                if not isinstance(result, Result):
                    raise ValueError('step must return Result')
                if self.guard:
                    trip = self.guard.check()
                    if trip is not None:
                        self.final = trip
                        return trip
                    validate('MotionOutcome', result.value)
                    outcome = result.value['outcome']
                    if outcome == 'running' and result.status != 'degraded':
                        raise ValueError('report intermediate motion as degraded/running')
                    if outcome != 'running':
                        result = self.final = self.guard.finish(outcome, result.reason)
                else:
                    self.session.check_result(self.sig, result)
                return result
            except Exception as exc:
                if self.guard:
                    self.final = self.guard.finish('protected', str(exc))
                    return self.final
                return Result('rejected' if isinstance(exc, (TypeError, ValueError, KeyError)) else 'unknown',
                              reason=str(exc))
        summary = ({k: observation.get(k) for k in ('frame', 'epoch', 'stamp_ns', 'kind')}
                   if isinstance(observation, dict) else None)
        with self.lock:
            return self._operate('step', run, summary)

    def close(self):
        def run(event):
            result = (self.guard.finish('protected', 'motion stream closed before arrival')
                      if self.guard else Result('effective', {'closed': True}))
            try:
                event['invoked'] = True
                self.handle.close()
            except Exception as exc:
                result = Result('unknown', result.value, f'stream cleanup failed: {exc}')
            finally:
                self.closed = True
                self.final = result
                self.session.release_stream(self)
            return result
        with self.lock:
            return self.final if self.closed else self._operate('close', run)

    def __enter__(self):
        return self

    def __exit__(self, *error):
        self.close()
