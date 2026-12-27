"""EVERY CORE FOR A PASS THAT MUST RUN IN ORDER, with the copper of one core.

A rescue pass takes its nets one after the other, and what one lays the next must go round: the loop cannot be cut into
parts. Its time, though, goes into a few PURE CALLS -- one gap's searches in their window, a part's fanout --, each a
function of the copper near it. So:

* the pass itself runs as it always did, in this process, one item after the other: every decision, every change of the
  board and every line of the log is its own;
* its pure calls go through `leaf(key, fn)`, which keeps each answer under a key of ALL the call reads. An answer is only
  ever taken for the very call it is the answer of, so the copper is the same whether the answer was kept or worked out;
* `spread(items)` forks children that run the items ahead of this process, on the board as it stood at the fork. All they
  hand back is the answers of their pure calls. A child that ran on a board that has changed since asked other calls:
  their keys are never asked for here, and what it did is lost, nothing more.

`aside(fn)` is the third way: one long call this process will ask for later, on what it knows now (a DRC of a file just
written), worked out by a child meanwhile.

At one core, or where a process cannot fork (Windows), `spread` is a plain loop, and `leaf` still answers a call made
before on the same copper. Only a run under `--escalation board` uses either (pair_exchange.opt_in).

KRT_CORES: how many processes at once (1: no fork). Unset: the cores this process may use, 16 at the most.
KRT_PAR_CHECK=1: each answer taken from the store is worked out again and compared: a difference is a key that leaves out
something its call reads, and is said in the log (`PAR CHECK`).
"""
import contextlib
import ctypes
import gc
import hashlib
import io
import mmap
import os
import pickle
import select
import signal
import struct
import sys
import time

import env_knobs

#: The answers kept: key -> the pickled answer (`leaf_reset` with each board), the one longest unused first: that one goes
#: when they are more than _KEPT_MAX bytes (most of what children run ahead is for a board that never comes).
_KEPT = {}
_KEPT_BYTES = [0]
_KEPT_MAX = 1 << 30

#: An answer taken is being worked out again (KRT_PAR_CHECK): a cache of the call's own must not answer it.
CHECKING = [False]

#: What the run did, for `report`.
_SAID = dict(calls=0, kept=0, ahead=0, forks=0, waits=0, waited=0.0, fork_s=0.0, work=0.0, wrong=0, aside=0,
             aside_s=0.0, gone=0)

_HUB = None         # the parent's end of the children there are (_Hub)
_ME = None          # in a child: its own end (_Child)
_ASIDE = set()      # the children of `aside` there are

_MSG = struct.Struct('<iBi16sQQ')
_BEGIN, _END, _START, _DONE, _FAIL = range(5)
_NO_KEY = b'\0' * 16
_TEAM_MSG = struct.Struct('<qqqq')


def _opt_in():
    import pair_exchange
    return pair_exchange.opt_in()


def wanted() -> bool:
    """Does this run keep the answers of its pure calls?"""
    return _opt_in()


def copper_of(pcb_data):
    """`spread`'s board number of a pass that adds copper and takes some off: how much there is. (Two boards of one
    number cost a call run ahead in vain, no more.)"""
    return lambda: len(pcb_data.segments) << 32 | len(pcb_data.vias)


def cores() -> int:
    """How many processes this run may keep busy at once."""
    if not hasattr(os, 'fork') or not hasattr(os, 'memfd_create'):
        return 1
    asked = env_knobs.CORES
    if asked:
        return max(1, asked)
    n = len(os.sched_getaffinity(0))
    try:                    # (a container's share of its host)
        with open('/sys/fs/cgroup/cpu.max', encoding='ascii') as f:
            quota, period = f.read().split()[:2]
        if quota != 'max':
            n = min(n, max(1, int(int(quota) / int(period))))
    except (OSError, ValueError):
        pass
    return min(n, 16)


def threads() -> int:
    """How many threads one long search of the router crate may use: this run's cores, eight at the most (more gained
    nothing), or a child's one."""
    return 1 if _ME is not None or not wanted() else min(cores(), 8)


def leaf_reset() -> None:
    """A new board: forget the last one's answers."""
    report()
    _KEPT.clear()
    _KEPT_BYTES[0] = 0
    for k in _SAID:
        _SAID[k] = 0


def report() -> None:
    """One line on what was kept and what ran ahead, where anything was."""
    if _ME is None and _SAID.get('teams'):
        print(f"Teams: {_SAID['teams']} over {cores()} core(s), {_SAID.get('shared', 0)} batch(es) shared out")
    if _ME is None and _SAID['calls']:
        s = _SAID
        print(f"Cores: {cores()}; {s['calls']} kept call(s): {s['kept']} answered from the store, {s['ahead']} of them run "
              f"ahead; {s['work']:.1f}s worked out here, {s['waits']} wait(s) {s['waited']:.1f}s, {s['forks']} fork(s) "
              f"{s['fork_s']:.1f}s, {_KEPT_BYTES[0] / 1e6:.0f} MB"
              + (f", {s['gone']} dropped for room" if s['gone'] else '')
              + (f"; {s['aside']} call(s) aside, {s['aside_s']:.1f}s waited for" if s['aside'] else '')
              + (f"; {s['wrong']} WRONG" if s['wrong'] else ''))


def key_of(*parts) -> bytes:
    """A key of `parts`, each bytes or something whose repr says all of it."""
    h = hashlib.blake2b(digest_size=16)
    for p in parts:
        if not isinstance(p, bytes):
            p = repr(p).encode('utf-8', 'surrogatepass')
        h.update(len(p).to_bytes(8, 'little'))
        h.update(p)
    return h.digest()


def _keep(key, blob):
    if key in _KEPT or len(blob) > _KEPT_MAX:
        return
    _KEPT[key] = blob
    _KEPT_BYTES[0] += len(blob)
    while _KEPT_BYTES[0] > _KEPT_MAX:
        _KEPT_BYTES[0] -= len(_KEPT.pop(next(iter(_KEPT))))
        _SAID['gone'] += 1


def _used(key):
    """The answer under `key`, now the one last used; None: there is none."""
    blob = _KEPT.pop(key, None)
    if blob is not None:
        _KEPT[key] = blob
    return blob


def leaf(key, fn, what=''):
    """`fn()`, or the answer it gave before under `key` (None: no key, always worked out). The answer of a kept call is a
    fresh copy each time, the caller's to change; so it must pickle, and hold nothing whose identity matters."""
    if key is None or not _opt_in():
        return fn()
    _SAID['calls'] += 1
    blob = _used(key)
    if blob is None and _HUB is not None:
        blob = _HUB.wait(key)
        _SAID['ahead'] += blob is not None
    if blob is not None:
        _SAID['kept'] += 1
        if env_knobs.PAR_CHECK and _ME is None:
            _check(blob, fn, what)
        return pickle.loads(blob)
    if _ME is not None:
        _ME.say(_START, key)
    t0 = time.perf_counter()
    try:
        value = fn()
    except BaseException:
        if _ME is not None:
            _ME.say(_FAIL, key)
        raise
    _SAID['work'] += time.perf_counter() - t0
    try:
        blob = pickle.dumps(value, 5)
    except Exception:                                          # noqa: BLE001 (an answer that cannot travel: not kept)
        if _ME is not None:
            _ME.say(_FAIL, key)
        return value
    _keep(key, blob)
    if _ME is not None:
        _ME.send(key, blob)
    return value


def _check(blob, fn, what):
    CHECKING[0] = True
    try:
        now = fn()
    finally:
        CHECKING[0] = False
    was, now = repr(pickle.loads(blob)), repr(pickle.loads(pickle.dumps(now, 5)))
    if was != now:
        _SAID['wrong'] += 1
        at = next((i for i, (a, b) in enumerate(zip(was, now)) if a != b), min(len(was), len(now)))
        print(f"PAR CHECK: a kept answer of {what or 'a call'} is not what the call gives now: "
              f"...{was[max(0, at - 60):at + 60]!r} / ...{now[max(0, at - 60):at + 60]!r}")


def _settle_in(out, err):
    """A child just forked: what it says goes to `out` and `err`, and it takes one core."""
    gc.freeze()                                     # (a collection leaves the parent's objects, and so its pages, alone)
    try:
        ctypes.CDLL(None).prctl(1, signal.SIGKILL)  # (PR_SET_PDEATHSIG: a parent killed takes its children along)
    except (OSError, AttributeError):
        pass
    os.dup2(out, 1)
    os.dup2(err, 2)
    try:
        import grid_router
        grid_router.plan_search_threads(1)
    except (ImportError, AttributeError):
        pass


class _Aside:
    """The answer of `fn()`, there when `get` asks: from the child at work on it, or worked out then."""

    def __init__(self, fn, fork, check):
        self.fn, self.pid, self.got, self.check = fn, None, None, check
        if not fork:
            return
        self.store, self.said = os.memfd_create('krt-aside'), os.memfd_create('krt-said')
        sys.stdout.flush()
        sys.stderr.flush()
        self.pid = os.fork()
        if self.pid:
            _ASIDE.add(self)
            _SAID['aside'] += 1
            return
        code = 1
        try:
            # (dropped: it leaves by the way of an exception, so its own child is killed and its folder removed)
            signal.signal(signal.SIGTERM, lambda *_a: sys.exit(1))
            null = os.open(os.devnull, os.O_WRONLY)
            _settle_in(self.said, null)
            sys.stdout = os.fdopen(1, 'w', encoding='utf-8', errors='surrogateescape')
            global _ME
            _ME = _Child(0, null, null)                 # (its own leaves stay its own)
            blob = memoryview(pickle.dumps(fn(), 5))
            sys.stdout.flush()
            while blob:
                blob = blob[os.write(self.store, blob):]
            code = 0
        finally:
            os._exit(code)

    def _end(self):
        """Wait for the child. -> (it ended well, its answer, what it printed)"""
        pid, self.pid = self.pid, None
        _ASIDE.discard(self)
        try:
            ok = os.waitpid(pid, 0)[1] == 0
        except ChildProcessError:
            ok = False
        blob, said = (_whole_file(fd) if ok else b'' for fd in (self.store, self.said))
        os.close(self.store)
        os.close(self.said)
        return ok, blob, said

    def get(self):
        if self.got is None:
            if self.pid:
                t0 = time.perf_counter()
                ok, blob, said = self._end()
                _SAID['aside_s'] += time.perf_counter() - t0
                if ok:
                    sys.stdout.write(said.decode('utf-8', 'surrogateescape'))
                    self.got = (pickle.loads(blob),)
                    if self.check and env_knobs.PAR_CHECK:
                        with contextlib.redirect_stdout(io.StringIO()):
                            again = self.fn()
                        if again != self.got[0]:
                            _SAID['wrong'] += 1
                            print('PAR CHECK: a call aside answered otherwise than here')
            if self.got is None:                        # (no child, or one that failed: its error is this call's)
                self.got = (self.fn(),)
        return self.got[0]

    def drop(self):
        """Nobody will ask."""
        if self.pid:
            os.kill(self.pid, signal.SIGTERM)
            self._end()


def _whole_file(fd):
    os.lseek(fd, 0, os.SEEK_SET)
    with os.fdopen(os.dup(fd), 'rb') as f:
        return f.read()


def aside(fn, check=True):
    """`fn()`, begun now by a child where a core is free for it: `.get()` gives its answer (and prints what it printed),
    `.drop()` ends it unasked, one of the two always. `fn` must read nothing that changes before `get`, and change nothing
    but its answer; that must pickle. `check`: KRT_PAR_CHECK=1 may ask it twice and compare."""
    return _Aside(fn, _HUB is None and _ME is None and len(_ASIDE) < cores() - 1 and _opt_in(), check)


def each(fns):
    """[fn() for fn in fns], each by a child, as many at once as there are cores; what they print comes in their order.
    `fns` as `aside` asks of its one."""
    if _HUB is not None or _ME is not None or cores() < 2 or not _opt_in():
        return [fn() for fn in fns]
    calls, ends = [], {}
    try:
        for fn in fns:
            while len(ends) >= cores():
                for r in select.select(list(ends), [], [])[0]:
                    del ends[r]
                    os.close(r)
            r, w = os.pipe()                        # (its one writer is the child: closed = the child has ended)
            calls.append(_Aside(fn, True, False))
            os.close(w)
            ends[r] = calls[-1]
        return [c.get() for c in calls]
    finally:
        for r in ends:
            os.close(r)
        for c in calls:
            if c.pid:
                c.drop()


class _Child:
    """A child's end: its messages go down one pipe, whole (each is shorter than PIPE_BUF), its answers into a file of its
    own in memory that the parent made before the fork: it never waits for the parent to read them."""

    def __init__(self, n, pipe, store):
        self.n, self.pipe, self.store, self.at, self.item = n, pipe, store, 0, -1

    def say(self, what, key=_NO_KEY, at=0, size=0):
        os.write(self.pipe, _MSG.pack(self.n, what, self.item, key, at, size))

    def send(self, key, blob):
        at, view = self.at, memoryview(blob)
        while view:
            view = view[os.write(self.store, view):]
        self.at += len(blob)
        self.say(_DONE, key, at, len(blob))


class _Seen:
    """What the parent knows of a child."""

    def __init__(self, pid, store):
        self.pid, self.store, self.item, self.started, self.alive = pid, store, -1, set(), True


class _Hub:
    """The parent's end: the children of one `spread`."""

    def __init__(self, items, n):
        self.items, self.n = items, n
        self.r, self.w = os.pipe()
        os.set_blocking(self.r, False)
        try:
            import fcntl
            fcntl.fcntl(self.w, 1031, 1 << 20)          # (F_SETPIPE_SZ)
        except OSError:
            pass
        self.turns_r, self.turns_w = os.pipe()          # (a byte for each core free: a child holds one while it works)
        os.write(self.turns_w, b'.' * n)
        self.kids, self.k, self.asked = [], 0, set()
        self.running = {}                               # key -> the child at work on it
        self.done = {}                                  # item -> the board it was last run through on
        self.board, self.tickets = None, None
        self.holds = False                              # (in a child: it holds a core's turn)

    # -- in the parent ---------------------------------------------------------------------------------------------
    def turn(self, k, board):
        """The parent comes to item `k`, the board at `board`. -> True in a child just forked."""
        self.k, self.asked = k, set()
        self.drain()
        self.bury()
        if board != self.board:
            # (the children there are finish the item they are at, and go)
            self.stop_tickets()
            self.board = board
        elif self.tickets is not None:
            return False
        todo = [j for j in range(k + 1, len(self.items)) if self.done.get(j) != board][:4096]
        if not todo:
            return False
        t0 = time.perf_counter()
        self.tickets = os.pipe()
        os.set_blocking(self.tickets[0], False)
        os.write(self.tickets[1], b''.join(j.to_bytes(4, 'little') for j in todo))
        sys.stdout.flush()
        sys.stderr.flush()
        for _ in range(min(self.n, len(todo))):
            store = os.memfd_create('krt-par')
            n = len(self.kids)
            pid = os.fork()
            if pid == 0:
                self.born(n, store)
                return True
            self.kids.append(_Seen(pid, store))
            _SAID['forks'] += 1
        _SAID['fork_s'] += time.perf_counter() - t0
        return False

    def stop_tickets(self):
        if self.tickets is not None:
            try:
                while os.read(self.tickets[0], 65536):
                    pass
            except BlockingIOError:
                pass
            for fd in self.tickets:
                os.close(fd)
            self.tickets = None

    def drain(self):
        try:
            data = os.read(self.r, _MSG.size * 25000)     # (whole messages)
        except BlockingIOError:
            return
        for n, what, item, key, at, size in _MSG.iter_unpack(data):
            kid = self.kids[n]
            if what == _BEGIN:
                kid.item, kid.started = item, set()
            elif what == _END:
                kid.item = -1
                self.done[item] = at
            elif what == _START:
                kid.started.add(key)
                self.running[key] = kid
            else:
                if self.running.get(key) is kid:
                    del self.running[key]
                if what == _DONE:
                    _keep(key, os.pread(kid.store, size, at))

    def reap(self, kid):
        """-> whether the child still runs"""
        if kid.alive:
            try:
                kid.alive = os.waitpid(kid.pid, os.WNOHANG)[0] == 0
            except ChildProcessError:
                kid.alive = False
        return kid.alive

    def bury(self):
        """Close what the children that are gone left open (a pass that re-forks at each change of the board has hundreds)."""
        gone = [kid for kid in self.kids if kid.store is not None and not self.reap(kid)]
        if gone:
            while select.select([self.r], [], [], 0)[0]:
                self.drain()
            for kid in gone:
                os.close(kid.store)
                kid.store = None

    def wait(self, key):
        """The answer a child has for `key` or is at work on, or None: nobody will have it. A child at the parent's own item
        that has started nothing the parent has not asked for is on the parent's path, and will come to it."""
        self.asked.add(key)
        self.drain()
        waits, t0 = False, 0.0
        while key not in _KEPT:
            kid = self.running.get(key)
            if kid is None:
                kid = next((c for c in self.kids if c.item == self.k and c.alive and c.started <= self.asked), None)
            if kid is None:
                break
            if not waits:
                waits, t0 = True, time.perf_counter()
                _SAID['waits'] += 1
            if not select.select([self.r], [], [], 0.5)[0] and not self.reap(kid):
                self.drain()                            # (gone, and what it said last is read)
                if self.running.get(key) is kid:
                    del self.running[key]
                continue
            self.drain()
        if waits:
            _SAID['waited'] += time.perf_counter() - t0
        return _used(key)

    def close(self):
        """The pass is over: what the children have is kept, and they go."""
        self.stop_tickets()
        for kid in self.kids:
            if self.reap(kid):
                os.kill(kid.pid, signal.SIGKILL)
                os.waitpid(kid.pid, 0)
        while select.select([self.r], [], [], 0)[0]:
            self.drain()
        for fd in (self.r, self.w, self.turns_r, self.turns_w, *(kid.store for kid in self.kids if kid.store is not None)):
            os.close(fd)

    # -- in a child ------------------------------------------------------------------------------------------------
    def born(self, n, store):
        global _HUB, _ME
        null = os.open(os.devnull, os.O_WRONLY)
        _settle_in(null, null)
        _HUB, _ME = None, _Child(n, self.w, store)

    def next_item(self):
        """The next item for this child, which holds a core's turn from here to `item_done`; None: no more."""
        os.read(self.turns_r, 1)
        self.holds = True
        try:
            got = os.read(self.tickets[0], 4)
        except BlockingIOError:
            got = b''
        if not got:
            self.give_back()
            return None
        _ME.item = int.from_bytes(got, 'little')
        _ME.say(_BEGIN)
        return _ME.item

    def item_done(self):
        _ME.say(_END, at=self.board)
        self.give_back()

    def give_back(self):
        if self.holds:
            self.holds = False
            os.write(self.turns_w, b'.')


class Team:
    """THE SAME LOOP IN EVERY PROCESS, its calls shared out: `mates` children are forked and go through the loop as this
    process does, each with tables of its own. `share(n, work)`: `work(i)` of every i below n, each worked out by one of
    them and handed to all, as a list. The answers do not depend on who gave them, so every process goes on alike, and the
    loop's outcome is the same with no mates at all.

    `work(i)` leaves the process as it found it, and its answer pickles. A child whose work fails goes; this process does
    what it had taken, and meets the error itself."""

    def __init__(self, mates, most):
        self.rank, self.n, self.most, self.base = 0, mates + 1, most, 0
        self.pids, self.early = {}, {}
        if not mates:
            return
        self.stores = [os.memfd_create('krt-team') for _ in range(self.n)]
        self.end = 0
        self.inbox = [os.pipe() for _ in range(self.n)]
        self.lock = os.pipe()
        os.write(self.lock[1], b'.')
        # (how many calls were taken; who took each of the batch's; which children are gone)
        self.mem = mmap.mmap(-1, 8 * (1 + most + self.n))
        sys.stdout.flush()
        sys.stderr.flush()
        for r in range(1, self.n):
            pid = os.fork()
            if pid == 0:
                global _HUB, _ME
                self.rank, self.pids = r, {}
                null = os.open(os.devnull, os.O_WRONLY)
                _settle_in(null, null)
                _HUB, _ME = None, _Child(0, null, null)
                return
            self.pids[r] = pid
        _SAID['teams'] = _SAID.get('teams', 0) + 1
        _search_threads(1)

    def _slot(self, k, value=None):
        if value is None:
            return struct.unpack_from('<q', self.mem, 8 * k)[0]
        struct.pack_into('<q', self.mem, 8 * k, value)

    def _take(self, n):
        """The next call of the batch nobody has taken, or None."""
        os.read(self.lock[0], 1)
        try:
            at = self._slot(0)
            if at >= self.base + n:
                return None
            self._slot(0, at + 1)
            self._slot(1 + at - self.base, self.rank)
            return at - self.base
        finally:
            os.write(self.lock[1], b'.')

    def _tell(self, i, answer):
        blob = pickle.dumps(answer, 5)
        at, done = self.end, 0
        self.end += len(blob)
        while done < len(blob):
            done += os.pwrite(self.stores[self.rank], memoryview(blob)[done:], at + done)
        for r in range(self.n):
            if r != self.rank and not self._slot(1 + self.most + r):
                os.write(self.inbox[r][1], _TEAM_MSG.pack(self.base + i, self.rank, at, len(blob)))

    def _heard(self, wait):
        """An answer another process told of, read into `early`; False where none came in `wait` seconds."""
        if not select.select([self.inbox[self.rank][0]], [], [], wait)[0]:
            return False
        at_, r, at, size = _TEAM_MSG.unpack(os.read(self.inbox[self.rank][0], _TEAM_MSG.size))
        if at_ >= self.base:                          # (it may be of a batch this process has not come to)
            self.early[at_] = pickle.loads(os.pread(self.stores[r], size, at))
        return True

    def _do(self, i, work):
        self.early[self.base + i] = answer = work(i)
        self._tell(i, answer)
        _SAID['shared'] = _SAID.get('shared', 0) + 1

    def share(self, n, work):
        if self.n == 1 or n < 1:
            return [work(i) for i in range(n)]
        if n > self.most:
            raise ValueError(f'a team of {self.most} calls at once asked for {n}')
        want = range(self.base, self.base + n)
        while (i := self._take(n)) is not None:
            self._do(i, work)
        while not all(k in self.early for k in want):
            if self._heard(0.5) or self.rank:         # (a child goes with its parent: _settle_in)
                continue
            for r in [r for r, pid in self.pids.items() if os.waitpid(pid, os.WNOHANG)[0]]:
                del self.pids[r]
                self._slot(1 + self.most + r, 1)
            while self._heard(0):
                pass
            for i in range(n):
                by = self._slot(1 + i)
                if by and by not in self.pids:        # (told again: it may have gone between two of the others)
                    if self.base + i in self.early:
                        self._tell(i, self.early[self.base + i])
                    else:
                        self._do(i, work)
                    self._slot(1 + i, 0)
        self.base += n
        return [self.early.pop(k) for k in want]

    def close(self):
        """The loop is over: a child ends here."""
        if self.rank:
            os._exit(0)
        if self.n == 1:
            return
        for pid in self.pids.values():
            os.kill(pid, signal.SIGKILL)
            os.waitpid(pid, 0)
        for fd in (*self.stores, *self.lock, *(fd for ends in self.inbox for fd in ends)):
            os.close(fd)
        self.mem.close()
        self.n = 1
        _search_threads(threads())


def _search_threads(n):
    """The threads of the crate's plan search, in this process."""
    try:
        import grid_router
        grid_router.plan_search_threads(n)
    except (ImportError, AttributeError):
        pass


def team(most):
    """A Team of every core for batches of `most` calls, or one of this process alone. In a child the loop ends in `close`:
    call it in a `finally`."""
    alone = _HUB is not None or _ME is not None or not _opt_in()
    return Team(0 if alone else min(cores(), most) - 1, most)


def spread(items, board=None):
    """`items` one after the other, as a plain loop gives them, while children run the later ones ahead (the module's text).
    `board()`: a number that moves with every change of the copper; the children are then forked anew from the board as it
    stands.

    Only for `for item in spread(items):` -- in a child the loop's body sees the items that child took, and the child ends
    where the loop does, by its last item, a `break`, a `return` or an exception: it never goes on as the parent."""
    global _HUB
    items = list(items)
    n = cores() if len(items) > 1 and _HUB is None and _ME is None and _opt_in() else 1
    if n < 2:
        yield from items
        return
    hub = _HUB = _Hub(items, n)
    try:
        for k, item in enumerate(items):
            if hub.turn(k, board() if board is not None else 0):
                while True:
                    k = hub.next_item()
                    if k is None:
                        return
                    yield items[k]
                    hub.item_done()
            yield item
    finally:
        if _ME is not None:
            hub.give_back()
            os._exit(0)
        _HUB = None
        hub.close()
