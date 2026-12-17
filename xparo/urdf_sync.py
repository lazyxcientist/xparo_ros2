"""The robot sends its own robot model (URDF + meshes) to its XPARO project.

Launch parameters (xparo_ros.py, launch/xparo_launch.py, ~/xparo_config.json):
    xparo_urdf       `auto` (the default of the node and the launch): the URDF robot_state_publisher publishes
                     on /robot_description (xparo_robot_description_topic). Nothing is read or sent while
                     nobody publishes it.
                     '' / off / false / none / 0: off -- nothing is ever read or sent (the only default of the
                     no-ROS `xparo-robot --urdf`).
                     Still taken, no longer documented: a file path to a .urdf / .xacro / .urdf.xacro, or
                     `package://pkg/path/robot.urdf.xacro` (re-expanded within 10 s of every save).
    xparo_urdf_args  'name:=value ...' xacro arguments (file paths only)

Quiet by default: in auto mode a project that does not take robot models (the website answers 404) gets one
log line per start and nothing else -- the lines about the model itself (a mesh left out, a broken URDF) are
held until the website has taken a robot model of this project once, and the network-error lines are not
printed before that. A file path (always set on purpose) logs everything, as before.

What happens (Engine.setup_urdf_sync starts it before connect; Engine.send_initial_data kicks it on
every connect, after a random 0-60 s so a fleet reconnecting at once does not arrive together):
 1. the xacro is expanded in a subprocess (30 s timeout; `--deps` lists the files it included, which
    are watched for changes too). A plain .urdf and auto mode need no xacro.
 2. every <mesh filename> of a <visual> or <collision> is collected: `package://pkg/rel` is found in
    the package's share folder (ament_index) and sent as `pkg/rel`; a `file://` or absolute path inside
    an installed package's share folder (what `$(find pkg)` expands to) is turned back into
    `package://pkg/rel`; any other mesh is sent as `xparo_meshes/<sha8>_<name>`, except a .gltf whose
    buffers are files: it goes into a folder of its own, `xparo_meshes/<key>/<name>`, with its buffers
    beside it as on disk (the key hashes the glTF, its buffers and their places, never where this robot
    keeps them), so two glTFs naming `visual.bin` in two folders each keep their own. Only regular files
    (symlinks followed: colcon --symlink-install) whose name AND target have a mesh extension
    (.stl .obj .dae .glb .gltf .bin) are read, so a URDF can never send any other file of this robot.
    A .gltf also sends the .bin buffers it names. Copies of one mesh (the same bytes) at one upload path
    are one file. Caps: 25 MB per mesh (2 MB per .gltf / URDF), 150 MB
    in all, 1000 files; a mesh over a cap is left out with a log line, the rest is still sent.
 3. the main file is sent as `urdf/<robot name>.urdf`. The set hash is the sha256 over the sorted
    'path<TAB>sha256<LF>' lines (the website computes the same, apps/world/robot_sync.set_hash).
    When it equals the hash the website acknowledged in the last hour of this run (also saved in
    <tmp>/xparo/<project>/urdf_sync.json) nothing is sent at all; a new run offers once, and an
    acknowledged set is offered again once an hour (an unchanged model gets 'same': one small request, no
    upload), so a model deleted on its page and turned back on comes back within the hour.
 4. otherwise: POST /api/world/robot/urdf/offer, then /file for each file the website asks for (meshes
    first, the URDF last, so the old model keeps rendering mid-sync), then /commit. The offer (the JSON
    requests sends) is never larger than the website takes (OFFER_MAX_BYTES, 1 MB: about 1000 meshes at
    400-character paths); a larger one is not sent, with a log line naming the cause.
Every 10 s the main file, the xacro's includes and the meshes are re-checked (mtime + size); in auto
mode a new /robot_description message triggers the same check.

What the website refuses (the rules of apps/world/robot_sync.py and lint.normalize_path are applied here first:
paths in NFC, the robot name cut to 69 characters, without bidi controls, so its lowercase fits 100):
 - one mesh it refuses (400, or 413 too_large / too_many_refs, on /file) is left out with a log line naming
   its path, and the rest is offered again at once, so the URDF and the good meshes still arrive. The
   refused path + sha256 is kept in urdf_sync.json: it is never sent again until the file changes.
 - an offer it refuses for its content (400, or 413 too_large / avatar_full), a refused URDF, or a file
   refused because the model is full (413 avatar_full / too_many_files on /file: the website counts only
   the files the commit keeps, so this set does not fit), is not offered again until the URDF or a mesh
   changes (the set hash is kept in urdf_sync.json).
 - 402 credits, 413 project_full / too_many_avatars / daily_upload_budget and 403 are about the project, not
   the files: tried again after an hour. A sync turned off on the model's page ('paused', also mid-sync on
   /file or /commit, or a model deleted there) is asked again every 6 minutes, so turning it back on takes
   effect within minutes (10 offers an hour: the website takes 12 an hour from one robot, and a restart's offer
   in the same hour must not be answered 429, which waits an hour).

Authentication: `Authorization: RobotToken <this robot's credential>`, else `Token <upload token>` (the
REST_API_TOKEN the website sent). Tokens are never logged. Answers: 503/429 wait for Retry-After; a 404
means the project does not take robot models: logged once, tried again after 24 h; 402/413 are logged
in plain words.
"""
import hashlib
import json
import os
import posixpath
import random
import re
import shlex
import shutil
import stat
import subprocess
import sys
import threading
import time
import unicodedata
import urllib.parse
import xml.etree.ElementTree as ET

MiB = 1024 * 1024
MESH_EXTENSIONS = frozenset({'.stl', '.obj', '.dae', '.glb', '.gltf', '.bin'})
TEXT_EXTENSIONS = frozenset({'.gltf'})     # the website reads these as text: 2 MB each
MAX_MESH_BYTES = 25 * MiB
MAX_TEXT_BYTES = 2 * MiB                   # the expanded URDF, a .gltf
MAX_TOTAL_BYTES = 150 * MiB
MAX_FILES = 1000
MAX_PATH = 400
MAX_SEGMENT = 120
NAME_MAX = 69          # the website's robot model name cap for a robot-sent name (apps/world/robot_sync.NAME_MAX)
KEY_MAX = 100          # ... and its lowercase is the model's key (a 100-character column)
BIDI_CONTROLS = '\u202a\u202b\u202c\u202d\u202e\u2066\u2067\u2068\u2069'
XACRO_TIMEOUT_S = 30
WATCH_S = 10
JITTER_S = 60
NOT_FOUND_BACKOFF_S = 24 * 3600
REFUSED_BACKOFF_S = 3600
PAUSED_RECHECK_S = 360     # 'paused' (sync off on the page, or the model deleted there): asked again this often
ACKED_RECHECK_S = 3600     # an acknowledged set is offered again this often ('same': nothing sent)
# the website's cap on the offer's JSON (apps/world/limits.ROBOT_SYNC_OFFER_MAX_BYTES): 1000 files at 400-character
# ASCII paths, every one visual, fit (~0.92 MiB); a larger offer (long non-ASCII names) is not sent
OFFER_MAX_BYTES = 1024 * 1024
FAIL_BACKOFF_S = (30, 60, 120, 300, 600, 1800, 3600)
RETRY_AFTER_MAX_S = 3600
HTTP_TIMEOUT_S = 60
STATE_FILE = 'urdf_sync.json'
AUTO = 'auto'
OFF_WORDS = frozenset({'', 'off', 'false', 'none', '0'})   # xparo_urdf values that mean off (any case)
DEFAULT_TOPIC = '/robot_description'
MESH_FOLDER = 'xparo_meshes'
OFFER_URL = '/api/world/robot/urdf/offer'
FILE_URL = '/api/world/robot/urdf/file'
COMMIT_URL = '/api/world/robot/urdf/commit'

_PKG_RE = re.compile(r'^package://([^/]+)/(.+)$')
_SCHEME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9+.-]*:')
_CONTROL_RE = re.compile(r'[\x00-\x1f\x7f-\x9f]')
_SURROGATE_RE = re.compile('[\ud800-\udfff]')
_DRIVE_RE = re.compile(r'^[A-Za-z]:')
_NAME_RE = re.compile(r'[^A-Za-z0-9_-]+')
_BIDI = dict.fromkeys(map(ord, BIDI_CONTROLS))
# answers that end a round but say nothing about the files: offer again (the website's codes)
ROUND_CODES = frozenset({'changed', 'expired', 'incomplete', 'stale', 'not_offered', 'bad_upload', 'no_file'})
# 413 codes about one file's content (that file is left out); other 413s are about the project or the model
FILE_413_CODES = frozenset({'too_large', 'too_many_refs'})
# 413 codes on /file about the whole set: the model with only this set's files does not fit (not offered again
# until the set changes; never the hourly retry that sent the same mesh again each time)
SET_413_CODES = frozenset({'avatar_full', 'too_many_files'})
# refusals about the project, not the files: tried again after REFUSED_BACKOFF_S
PROJECT_413_CODES = frozenset({'project_full', 'too_many_avatars', 'daily_upload_budget'})


class UrdfSyncError(Exception):
    """A plain-language reason the robot model was not sent (logged as is)."""


def offer_bytes(bundle):
    """The size of the offer as requests sends it (json= is json.dumps(..., allow_nan=False) in UTF-8)."""
    return len(json.dumps(bundle.offer(), allow_nan=False).encode('utf-8'))


def offer_too_large(bundle, size):
    return (f'Robot model {bundle.name} was not sent: its list of {len(bundle.files)} files is {size:,} bytes and '
            f'the website takes at most {OFFER_MAX_BYTES:,} (too many or too long mesh paths). Use fewer meshes or '
            'shorter package, folder and file names; it is sent again when the files change.')


OFFER_REFUSED_TOO_LARGE = ('The website refused the list of files as too large (too many or too long mesh paths). '
                           'Use fewer meshes or shorter package, folder and file names; it is sent again when the '
                           'files change.')


def set_hash(entries):
    """sha256 over the sorted 'path<TAB>sha256<LF>' lines of (path, sha256) pairs -- the same as the
    website's apps/world/robot_sync.set_hash."""
    lines = sorted(f'{path}\t{sha}\n' for path, sha in entries)
    return hashlib.sha256(''.join(lines).encode('utf-8')).hexdigest()


def parse_args(text):
    """xparo_urdf_args 'a:=1 b:="two words"' -> ['a:=1', 'b:=two words'] (xacro's mapping form)."""
    if not text or not str(text).strip():
        return []
    try:
        parts = shlex.split(str(text))
    except ValueError as exc:
        raise UrdfSyncError(f'xparo_urdf_args could not be read ({exc}).')
    for part in parts:
        if ':=' not in part or part.startswith(':='):
            raise UrdfSyncError(f'xparo_urdf_args takes name:=value pairs; "{part[:60]}" is not one.')
    return parts


def _ext(name):
    return os.path.splitext(str(name).lower())[1]


def _cap(name):
    return MAX_TEXT_BYTES if _ext(name) in TEXT_EXTENSIONS else MAX_MESH_BYTES


def nfc(text):
    return unicodedata.normalize('NFC', text)


def safe_upload_path(path):
    """True when the website stores `path` as is (apps/world/lint.normalize_path's rules: NFC, relative, no
    drive letter, no empty / . / .. / hidden folder or file names, no backslash, control characters or broken
    characters, length caps -- its lowercase too)."""
    if not path or len(path) > MAX_PATH or len(path.lower()) > MAX_PATH or '\\' in path or _CONTROL_RE.search(path) \
            or _SURROGATE_RE.search(path) or path.startswith('/') or _DRIVE_RE.match(path) or nfc(path) != path:
        return False
    for segment in path.split('/'):
        if segment in ('', '.', '..') or segment.startswith('.') or len(segment) > MAX_SEGMENT:
            return False
    return True


class Packages:
    """Where installed ROS 2 packages live (ament_index), injectable for tests.

    share(pkg) -> the package's share folder or None; owner(abs_path) -> (pkg, rel) when the path lies
    inside an installed package's share folder (the longest match), else None."""

    def __init__(self, shares=None):
        self._shares = shares       # {pkg: share folder}; None = ask ament_index (lazily, once)

    def _all(self):
        if self._shares is None:
            try:
                from ament_index_python.packages import get_packages_with_prefixes
                self._shares = {pkg: os.path.join(prefix, 'share', pkg)
                                for pkg, prefix in get_packages_with_prefixes().items()}
            except Exception:       # no ROS environment sourced: nothing resolves
                self._shares = {}
        return self._shares

    def share(self, pkg):
        return self._all().get(pkg)

    def owner(self, path):
        candidates = {os.path.abspath(path), os.path.realpath(path)}
        best = None
        for pkg, share in self._all().items():
            for root in {os.path.abspath(share), os.path.realpath(share)}:
                for candidate in candidates:
                    if candidate.startswith(root.rstrip(os.sep) + os.sep):
                        rel = os.path.relpath(candidate, root).replace(os.sep, '/')
                        if best is None or len(root) > best[2]:
                            best = (pkg, rel, len(root))
        return (best[0], best[1]) if best else None


def is_off(spec):
    """True when the xparo_urdf value means off: '' or off / false / none / 0 in any case (a launch or
    `ros2 run -p` value YAML-read as a bool arrives here as 'False')."""
    return str(spec if spec is not None else '').strip().lower() in OFF_WORDS


def is_auto(spec):
    return str(spec if spec is not None else '').strip().lower() == AUTO


def resolve_source(spec, packages):
    """The xparo_urdf value -> None (off), AUTO, or the absolute path of the URDF / xacro file."""
    if is_off(spec):
        return None
    if is_auto(spec):
        return AUTO
    spec = str(spec).strip()
    match = _PKG_RE.match(spec)
    if match:
        share = packages.share(match.group(1))
        if share is None:
            raise UrdfSyncError(f'xparo_urdf names the package "{match.group(1)}", which is not installed here '
                                '(source the workspace that has it before launching xparo).')
        path = os.path.join(share, match.group(2))
    elif spec.lower().startswith('file://'):
        path = urllib.parse.unquote(spec[7:])
    else:
        path = os.path.expanduser(spec)
    path = os.path.abspath(path)
    if not os.path.isfile(path):
        raise UrdfSyncError(f'xparo_urdf points at {path}, which is not a file.')
    return path


def is_xacro(path):
    return str(path).lower().endswith('.xacro')


def xacro_command():
    exe = shutil.which('xacro')
    if exe:
        return [exe]
    return [sys.executable, '-c', 'import sys, xacro; sys.argv[0] = "xacro"; sys.exit(xacro.main())']


def _last_line(text, limit=300):
    lines = [line.strip() for line in (text or '').splitlines() if line.strip()]
    return (lines[-1] if lines else 'no error message')[:limit]


def expand(path, args=(), run=subprocess.run, timeout=XACRO_TIMEOUT_S):
    """(URDF text, [files to watch]). A .xacro goes through xacro in a subprocess (never in this
    process: xacro keeps global state, and a hang or crash there must not take xparo down)."""
    if not is_xacro(path):
        if os.path.getsize(path) > MAX_TEXT_BYTES:
            raise UrdfSyncError(f'{path} is larger than 2 MB; the robot model was not sent.')
        with open(path, 'r', encoding='utf-8', errors='replace') as file:
            return file.read(), [path]
    command = xacro_command()
    try:
        out = run(command + [path] + list(args), capture_output=True, text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        raise UrdfSyncError(f'xacro took longer than {timeout} s on {path}; the robot model was not sent.')
    except OSError as exc:
        raise UrdfSyncError(f'xacro could not be started ({exc.strerror or exc}). '
                            'Install it with: sudo apt install ros-$ROS_DISTRO-xacro')
    if out.returncode != 0:
        raise UrdfSyncError(f'xacro failed on {path}: {_last_line(out.stderr)}')
    watch = [path]
    try:
        deps = run(command + ['--deps', path] + list(args), capture_output=True, text=True, timeout=timeout)
        if deps.returncode == 0:
            watch += [p for p in deps.stdout.split() if p and p != path]
    except (subprocess.TimeoutExpired, OSError):
        pass
    return out.stdout, watch


class FileEntry:
    __slots__ = ('local', 'data', 'sha256', 'size', 'visual')

    def __init__(self, local, data, sha256, size, visual):
        self.local, self.data, self.sha256, self.size, self.visual = local, data, sha256, size, visual


class Bundle:
    """The robot model to send: name, main path, files {path: FileEntry}, visual paths, set hash, and
    the meshes left out (messages)."""

    def __init__(self, name, main, files, left_out, notes=()):
        self.name, self.main, self.files, self.left_out = name, main, files, left_out
        self.notes = list(notes)
        self.hash = set_hash((path, entry.sha256) for path, entry in files.items())

    def without(self, paths):
        """This bundle without `paths` (never the main file): what is offered when the website refused them."""
        drop = set(paths) - {self.main}
        if not drop:
            return self
        return Bundle(self.name, self.main, {p: e for p, e in self.files.items() if p not in drop},
                      self.left_out, self.notes)

    @property
    def visual(self):
        return sorted(path for path, entry in self.files.items() if entry.visual)

    def offer(self):
        return {'name': self.name, 'hash': self.hash, 'main': self.main,
                'files': [{'path': p, 'sha256': e.sha256, 'size': e.size} for p, e in sorted(self.files.items())],
                'visual': self.visual}

    def send_order(self, need):
        """Meshes first, the URDF last (the model on the website keeps its old URDF until the end)."""
        need = [p for p in need if p in self.files]
        return sorted(need, key=lambda p: (p == self.main, p))


def _hash_file(path, limit):
    digest, size = hashlib.sha256(), 0
    with open(path, 'rb') as file:
        while True:
            chunk = file.read(MiB)
            if not chunk:
                break
            size += len(chunk)
            if size > limit:
                return None, size
            digest.update(chunk)
    return digest.hexdigest(), size


def _mesh_facts(local):
    """((sha256, size), None) for a mesh file that may be sent, else (None, why). Only a regular file whose name AND
    target (symlinks followed) have a mesh extension is ever read."""
    real = os.path.realpath(local)
    if _ext(local) not in MESH_EXTENSIONS or _ext(real) not in MESH_EXTENSIONS:
        return None, 'not a mesh file (.stl .obj .dae .glb .gltf .bin)'
    try:
        info = os.stat(real)
    except OSError:
        return None, 'file not found'
    if not stat.S_ISREG(info.st_mode):
        return None, 'not a regular file'
    cap = _cap(real)
    if info.st_size > cap:
        return None, f'larger than {cap // MiB} MB'
    try:
        sha, size = _hash_file(real, cap)
    except OSError as exc:
        return None, f'could not be read ({exc.strerror or exc})'
    if sha is None:
        return None, f'larger than {cap // MiB} MB'
    return (sha, size), None


def _gltf_file_uris(local):
    """The buffer URIs of a .gltf that name files of their own (relative, URL-decoded), in order; [] when it has
    none or is not readable JSON. Embedded (data:) and absolute ones are not files sent with it."""
    try:
        with open(os.path.realpath(local), 'r', encoding='utf-8') as file:
            doc = json.load(file)
    except (OSError, ValueError):
        return []
    buffers = doc.get('buffers') if isinstance(doc, dict) else None
    uris = []
    for buffer in buffers if isinstance(buffers, list) else []:
        uri = buffer.get('uri') if isinstance(buffer, dict) else None
        if not isinstance(uri, str) or not uri or _SCHEME_RE.match(uri) or uri.startswith('/'):
            continue
        uris.append((uri, urllib.parse.unquote(uri)))
    return uris


class _Collector:
    def __init__(self, packages, base_dir):
        self.packages, self.base_dir = packages, base_dir
        self.files, self.lower, self.left_out = {}, {}, []
        self.total = 0
        self.refs = {}          # mesh filename -> new filename (or None when left out)
        self._known = {}        # local path -> _mesh_facts(local): each file is read once per build
        self._folders = set()   # 'xparo_meshes/<key>/': the folders of out-of-package glTFs (_outside_path)

    def leave_out(self, ref, why):
        self.left_out.append(f'{ref[:200]}: {why}')

    def facts(self, local):
        if local not in self._known:
            self._known[local] = _mesh_facts(local)
        return self._known[local]

    def _read(self, local, ref):
        """(sha256, size) of a mesh file that may be sent, or None (with the reason logged)."""
        facts, why = self.facts(local)
        if facts is None:
            self.leave_out(ref, why)
        return facts

    def add(self, path, local, ref, visual, sha_size=None):
        """Adds one file at upload path `path` (in NFC, as the website stores it: a name copied from macOS is
        decomposed, NFD); the path it went in at, or None. The same file, or a copy of it (the same bytes: one
        mesh copied into two folders), at a path already taken is that file."""
        path = nfc(path)
        if not safe_upload_path(path):
            self.leave_out(ref, 'its path cannot be stored (hidden, too long or odd characters)')
            return None
        known = self.lower.get(path.lower())
        if known is not None:
            entry = self.files[known]
            if known == path and (os.path.realpath(entry.local) == os.path.realpath(local)
                                  or (sha_size or self.facts(local)[0] or (None,))[0] == entry.sha256):
                entry.visual = entry.visual or visual
                return path
            self.leave_out(ref, f'another file is already sent as {known}')
            return None
        sha_size = sha_size or self._read(local, ref)
        if sha_size is None:
            return None
        sha, size = sha_size
        if len(self.files) + 1 >= MAX_FILES:      # one place stays for the URDF itself
            self.leave_out(ref, f'more than {MAX_FILES} files')
            return None
        if self.total + size > MAX_TOTAL_BYTES - MAX_TEXT_BYTES:
            self.leave_out(ref, f'the robot model would pass {MAX_TOTAL_BYTES // MiB} MB')
            return None
        self.files[path] = FileEntry(local, None, sha, size, visual)
        self.lower[path.lower()] = path
        self.total += size
        if _ext(path) == '.gltf':
            self._gltf_buffers(path, local, visual)
        return path

    def _gltf_buffers(self, path, local, visual):
        """Adds the buffer files a .gltf names, each at its URI relative to the glTF's upload path (where a loader
        on the website looks for it), read from the same place relative to the glTF on this robot. An
        out-of-package glTF's buffers stay inside its own folder, xparo_meshes/<key>/ (_outside_path)."""
        parts = path.split('/')
        own = f'{parts[0]}/{parts[1]}/' if len(parts) > 2 else ''
        own = own if own in self._folders else ''
        for uri, rel in _gltf_file_uris(local):
            target = posixpath.normpath(posixpath.join(posixpath.dirname(path), rel))
            if target.startswith('../') or target == '..' or not target.startswith(own):
                self.leave_out(uri, 'a glTF buffer outside the mesh folder')
                continue
            self.add(target, os.path.join(os.path.dirname(local), *rel.split('/')), uri, visual)

    def _outside_path(self, local, sha):
        """The upload path of a mesh outside every installed package. A mesh with no files of its own beside it:
        xparo_meshes/<sha8>_<name>. A .gltf whose buffers are files: a folder of its own, xparo_meshes/<key>/,
        holding the glTF and its buffers at the same places relative to each other as on disk (two glTFs naming
        'visual.bin' in two folders each keep their own). The key is a hash of the glTF, its buffers' URIs and
        bytes and their places relative to it, never of where the robot keeps them: the same files anywhere on
        any robot give the same paths, so the robots of one model never take turns re-sending it."""
        base = os.path.basename(local)
        uris = _gltf_file_uris(local) if _ext(local) == '.gltf' else []
        if not uris:
            return f'{MESH_FOLDER}/{sha[:8]}_{base}'
        # root: the folder that holds the glTF and every buffer it names (the most folders a buffer climbs above
        # the glTF; one climbing past the file system's root is left out by _gltf_buffers)
        here = os.path.dirname(os.path.abspath(local))
        depth = len([part for part in here.split(os.sep) if part])
        up = 0
        for _uri, rel in uris:
            segments = posixpath.normpath(rel).split('/')
            climb = len(segments) - len([s for s in segments if s != '..'])
            if climb <= depth:
                up = max(up, climb)
        root = here
        for _ in range(up):
            root = os.path.dirname(root)
        inner = os.path.relpath(local, root).replace(os.sep, '/')
        key = hashlib.sha256(f'{sha}\0{inner}'.encode('utf-8', 'surrogatepass'))
        for _uri, rel in sorted(uris):
            facts = self.facts(os.path.join(os.path.dirname(local), *rel.split('/')))[0]
            key.update(f'\0{rel}\0{facts[0] if facts else "-"}'.encode('utf-8', 'surrogatepass'))
        folder = f'{MESH_FOLDER}/{key.hexdigest()[:8]}/'
        self._folders.add(folder)
        return folder + inner

    def mesh(self, ref, visual):
        """The filename to write for this <mesh filename=ref>, or None (left unchanged)."""
        if ref in self.refs:
            new = self.refs[ref]
            if new is not None:
                self.files[self.lower[self._path_of(new).lower()]].visual |= visual
            return new
        new = self._mesh(ref, visual)
        self.refs[ref] = new
        return new

    @staticmethod
    def _path_of(new_ref):
        match = _PKG_RE.match(new_ref)
        return f'{match.group(1)}/{match.group(2)}' if match else new_ref

    def _mesh(self, ref, visual):
        match = _PKG_RE.match(ref)
        if match:
            pkg, rel = match.group(1), posixpath.normpath(match.group(2))
            if rel.startswith('../') or rel in ('..', '.'):
                self.leave_out(ref, 'a path outside its package')
                return None
            share = self.packages.share(pkg)
            if share is None:
                self.leave_out(ref, f'the package "{pkg}" is not installed here')
                return None
            added = self.add(f'{pkg}/{rel}', os.path.join(share, *rel.split('/')), ref, visual)
            if added is None:
                return None
            # the URDF names the file as it is stored (NFC; normalised folders), so the website finds it
            return ref if f'package://{added}' == ref else f'package://{added}'
        if ref.lower().startswith('file://'):
            local = urllib.parse.unquote(ref[7:])
        elif ref.startswith('/'):
            local = ref
        elif '$(' in ref or '${' in ref or _SCHEME_RE.match(ref):
            self.leave_out(ref, 'a filename this robot cannot resolve')
            return None
        elif self.base_dir:
            local = os.path.join(self.base_dir, ref)
        else:
            self.leave_out(ref, 'a relative filename without a file to be relative to')
            return None
        local = os.path.abspath(local)
        owner = self.packages.owner(local)
        if owner is not None:
            pkg, rel = owner
            added = self.add(f'{pkg}/{rel}', local, ref, visual)
            return f'package://{added}' if added is not None else None
        sha_size = self._read(local, ref)
        if sha_size is None:
            return None
        added = self.add(self._outside_path(local, sha_size[0]), local, ref, visual, sha_size)
        return f'package://{added}' if added is not None else None


def robot_file_name(name):
    return (_NAME_RE.sub('_', name).strip('_') or 'robot')[:80]


def website_name(raw):
    """(the URDF <robot name> as the website takes it, a note when it had to change it): bidi embedding /
    override / isolate controls removed (an override is refused there), cut to NAME_MAX characters so that
    its lowercase -- the model's key -- fits KEY_MAX ('İ' lower-cases to two characters). Raises
    UrdfSyncError when nothing is left."""
    name = ' '.join(str(raw).translate(_BIDI).split())
    if not name:
        raise UrdfSyncError('The URDF\'s <robot name="..."> has no letters the website can show; '
                            'the robot model was not sent. Rename the robot in its URDF.')
    sent = name
    while len(sent) > NAME_MAX or len(sent.lower()) > KEY_MAX:
        sent = sent[:-1]
    sent = sent.rstrip()
    note = None
    if sent != name:
        note = (f'The robot name in the URDF is shortened to {len(sent)} characters for the website: "{sent}" '
                f'(robots whose names start the same share one model there; a shorter name avoids that).')
    elif name != str(raw).strip():
        note = f'The robot name in the URDF is sent as "{sent}" (without its direction-control characters).'
    return sent, note


def build_bundle(text, packages, base_dir=None):
    """The Bundle of an expanded URDF text (raises UrdfSyncError)."""
    if len(text.encode('utf-8')) > MAX_TEXT_BYTES:
        raise UrdfSyncError('The expanded URDF is larger than 2 MB; the robot model was not sent.')
    try:
        root = ET.fromstring(text)      # comments are dropped by the default parser
    except ET.ParseError as exc:
        raise UrdfSyncError(f'The URDF is not valid XML ({exc}); the robot model was not sent.')
    if root.tag != 'robot':
        raise UrdfSyncError('The URDF does not start with <robot>; the robot model was not sent.')
    raw_name = (root.get('name') or '').strip()
    if not raw_name:
        raise UrdfSyncError('The URDF has no <robot name="...">; the robot model was not sent.')
    name, note = website_name(raw_name)
    collector = _Collector(packages, base_dir)
    for kind in ('visual', 'collision'):
        for element in root.iter(kind):
            for mesh in element.iter('mesh'):
                ref = (mesh.get('filename') or '').strip()
                if not ref:
                    continue
                new = collector.mesh(ref, kind == 'visual')
                if new is not None and new != ref:
                    mesh.set('filename', new)
    data = ('<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n').encode('utf-8')
    if len(data) > MAX_TEXT_BYTES:
        raise UrdfSyncError('The expanded URDF is larger than 2 MB; the robot model was not sent.')
    main = f'urdf/{robot_file_name(name)}.urdf'
    if main.lower() in collector.lower:
        raise UrdfSyncError(f'A mesh is already sent as {main}; the robot model was not sent.')
    files = dict(collector.files)
    files[main] = FileEntry(None, data, hashlib.sha256(data).hexdigest(), len(data), True)
    return Bundle(name, main, files, collector.left_out, [note] if note else [])


# ---------------------------------------------------------------- transport

class Answer:
    __slots__ = ('status', 'body', 'retry_after')

    def __init__(self, status, body, retry_after):
        self.status, self.body, self.retry_after = status, body, retry_after

    @property
    def message(self):
        if isinstance(self.body, dict) and isinstance(self.body.get('error'), str):
            return self.body['error'][:300]
        return f'HTTP {self.status}'

    @property
    def code(self):
        return self.body.get('code') if isinstance(self.body, dict) else None

    @property
    def field(self):
        return self.body.get('field') if isinstance(self.body, dict) else None


def _retry_after(headers):
    try:
        value = int(str(headers.get('Retry-After', '')).strip())
    except (TypeError, ValueError):
        return None
    return max(1, min(RETRY_AFTER_MAX_S, value))


class Http:
    """POSTs to the website with the robot's Authorization header (never logged)."""

    def __init__(self, base_url, auth, session=None, timeout=HTTP_TIMEOUT_S):
        self.base_url, self.auth, self.timeout = base_url, auth, timeout
        self._session = session

    def session(self):
        if self._session is None:
            import requests
            self._session = requests.Session()
        return self._session

    def _url(self, path):
        base = self.base_url() if callable(self.base_url) else self.base_url
        if not base:
            return None
        return str(base).rstrip('/') + path

    def post(self, path, json_body=None, data=None, files=None):
        """An Answer, or None when there is no website address or no credential yet. Network errors
        raise OSError-like exceptions from requests (the caller backs off)."""
        url, header = self._url(path), self.auth()
        if not url or not header:
            return None
        response = self.session().post(url, json=json_body, data=data, files=files,
                                       headers={'Authorization': header}, timeout=self.timeout,
                                       allow_redirects=False)
        try:
            body = response.json()
        except ValueError:
            body = None
        return Answer(response.status_code, body, _retry_after(response.headers))


# ---------------------------------------------------------------- the sync

class _Stop(Exception):
    """Ends one sync round: (result, seconds to wait before the next try or None)."""

    def __init__(self, result, wait=None):
        super().__init__(result)
        self.result, self.wait = result, wait


class _FileRefused(Exception):
    """The website refused one file's content (/file: 400, or 413 too_large / too_many_refs)."""

    def __init__(self, path, message):
        super().__init__(path)
        self.path, self.message = path, message


class _SetRefused(Exception):
    """The website refused this file set for its content (the offer, or the URDF itself): not offered again
    until the set changes."""

    def __init__(self, message):
        super().__init__(message)
        self.message = message


class UrdfSync:
    """Keeps the project's robot model in step with this robot's URDF (see the module docstring).

    Thread-free core for tests: kick() / on_robot_description() / step(); start() runs step() in a
    daemon thread."""

    def __init__(self, source, args, state_dir, base_url, auth, packages=None, run=subprocess.run,
                 session=None, clock=time.monotonic, rng=random.random, log=print):
        self.spec = (source or '').strip()
        self.args_text = args or ''
        self.state_dir = state_dir
        self.packages = packages or Packages()
        self.run = run
        self.http = Http(base_url, auth, session=session)
        self.clock, self.rng, self._log = clock, rng, log
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._thread = None
        self._stopped = False
        self._connected = False
        self._kick_at = None
        self._pending = False
        self._triggers = 0        # counts triggers, so one arriving mid-sync is not lost
        self._retry_at = 0.0
        self._fails = 0
        self._last_watch = None
        self._watch = []
        self._fingerprint = None
        self._description = None
        self._said = set()
        # auto mode (the default) is quiet until the website has taken a robot model of this project: see the
        # module docstring. _takes_models: None = not known yet, True = a 2xx offer answer (this run, or a model
        # acknowledged in an earlier run: urdf_sync.json), False = 404.
        self.quiet = is_auto(self.spec)
        self._takes_models = None
        self._held = {}           # key -> message, said once the website takes robot models
        self._listeners = []      # fn(result, body): the website's answers (sim_link reads world_url)
        self._prompt = False      # sim mode: no connect jitter (hurry())
        self.last_result = None
        self.sent_rounds = 0      # offers that led to an upload + commit (tests, the end-to-end check)
        # the hash the website acknowledged during THIS run: a new run offers once even when the saved state
        # matches (an answer 'same' is one indexed query), so a model deleted on the page and turned back on
        # comes back on the robot's next start; reconnects within a run send nothing for an unchanged model
        self._acked = None
        self._acked_at = None     # clock() of that answer: an acknowledged set is offered again after ACKED_RECHECK_S
        self._recheck_after = 0.0  # ... at most once per ACKED_RECHECK_S (a refused or broken set is not re-read often)

    # ---------------- logging (one line per result; never a token)
    def log(self, message):
        try:
            self._log(f'[xparo urdf] {message}')
        except Exception:
            pass

    def log_once(self, key, message):
        if key not in self._said:
            self._said.add(key)
            self.log(message)

    def _quiet_now(self):
        """True while auto mode does not know yet that this project takes robot models."""
        if not self.quiet or self._takes_models is True:
            return False
        if self._takes_models is None and self.load_state().get('avatar_id'):
            self._takes_models = True         # a model of this robot was acknowledged in an earlier run
            return False
        return True

    def say(self, key, message):
        """log_once, except about the model itself while _quiet_now(): held until the website takes models."""
        if self._quiet_now():
            self._held.setdefault(key, message)
        else:
            self.log_once(key, message)

    def _takes(self, takes):
        """The website answered an offer: 2xx (takes robot models: the held lines are said) or 404 (dropped)."""
        if self._takes_models is True and takes:
            return
        self._takes_models = takes
        held, self._held = self._held, {}
        if takes:
            for key, message in held.items():
                self.log_once(key, message)

    # ---------------- answers (sim_link.SimLink reads world_url from them)
    def add_listener(self, listener):
        self._listeners.append(listener)

    def _tell(self, result, body):
        for listener in list(self._listeners):
            try:
                listener(result, body if isinstance(body, dict) else {})
            except Exception:
                pass

    def hurry(self):
        """Sim mode: the robot model is offered without the 0-60 s connect jitter (now, if a kick waits)."""
        with self._lock:
            self._prompt = True
            if self._kick_at is not None:
                self._kick_at = min(self._kick_at, self.clock())
        self._wake.set()

    # ---------------- state
    @property
    def state_path(self):
        return os.path.join(self.state_dir, STATE_FILE)

    def load_state(self):
        try:
            with open(self.state_path, 'r') as file:
                state = json.load(file)
            return state if isinstance(state, dict) else {}
        except (OSError, ValueError):
            return {}

    def save_state(self, drop=(), **fields):
        os.makedirs(self.state_dir, exist_ok=True)
        state = self.load_state()
        state.update(fields)
        for key in drop:
            state.pop(key, None)
        tmp = self.state_path + '.tmp'
        with open(tmp, 'w') as file:
            json.dump(state, file)
        os.replace(tmp, self.state_path)

    # ---------------- triggers
    def kick(self, jitter=True):
        """The transport is connected: sync after 0-60 s (or now)."""
        with self._lock:
            self._connected = True
            self._kick_at = self.clock() + (self.rng() * JITTER_S if jitter and not self._prompt else 0.0)
        self._wake.set()

    def on_robot_description(self, text):
        with self._lock:
            if text != self._description:
                self._description = text
                self._pending = True
                self._triggers += 1
        self._wake.set()

    def subscribe(self, node, topic=DEFAULT_TOPIC):
        """auto mode: /robot_description, or the xparo_robot_description_topic (a namespaced robot's
        /<ns>/robot_description) -- reliable + transient_local, like robot_state_publisher."""
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._subscription = node.create_subscription(
            String, str(topic or '').strip() or DEFAULT_TOPIC, lambda msg: self.on_robot_description(msg.data), qos)
        return self._subscription

    def _fingerprint_now(self):
        out = []
        for path in self._watch:
            try:
                info = os.stat(path)
                out.append((path, info.st_mtime_ns, info.st_size))
            except OSError:
                out.append((path, None, None))
        return tuple(out)

    # ---------------- the loop
    def step(self):
        """One decision; returns what happened ('idle' when nothing was due)."""
        now = self.clock()
        with self._lock:
            if not self._connected:
                return 'idle'
            if self._kick_at is not None and now >= self._kick_at:
                self._kick_at = None
                self._pending = True
                self._triggers += 1
        if self._last_watch is None or now - self._last_watch >= WATCH_S:
            self._last_watch = now
            if self._watch and self._fingerprint_now() != self._fingerprint:
                with self._lock:
                    self._pending = True
                    self._triggers += 1
        if not self._pending and self._acked is not None and not self._ack_fresh(now) and now >= self._recheck_after:
            self._recheck_after = now + ACKED_RECHECK_S
            with self._lock:                  # the hourly check: is the acknowledged set still there?
                self._pending = True
                self._triggers += 1
        if not self._pending or now < self._retry_at:
            return 'idle'
        with self._lock:
            triggers = self._triggers
        try:
            result, wait = self.sync_once(), None
        except _Stop as stop:
            result, wait = stop.result, stop.wait
        except Exception as exc:      # never take the xparo node down
            self.log(f'The robot model could not be sent ({type(exc).__name__}); trying again later.')
            result, wait = 'error', self._fail_wait()
        self.last_result = result
        if wait is None:
            with self._lock:
                if self._triggers == triggers:
                    self._pending = False
            self._fails = 0
            self._retry_at = 0.0
        else:
            self._retry_at = self.clock() + wait
        return result

    def _ack_fresh(self, now):
        return self._acked_at is not None and now - self._acked_at < ACKED_RECHECK_S

    def _acknowledged(self, digest):
        self._acked, self._acked_at = digest, self.clock()

    def _fail_wait(self):
        wait = FAIL_BACKOFF_S[min(self._fails, len(FAIL_BACKOFF_S) - 1)]
        self._fails += 1
        return wait

    def _next_wait(self):
        now = self.clock()
        waits = [WATCH_S]
        if self._kick_at is not None:
            waits.append(self._kick_at - now)
        if self._pending and self._retry_at > now:
            waits.append(self._retry_at - now)
        return max(0.05, min(waits))

    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._loop, name='xparo-urdf-sync', daemon=True)
            self._thread.start()
        return self

    def stop(self):
        self._stopped = True
        self._wake.set()

    def _loop(self):
        while not self._stopped:
            self.step()
            self._wake.wait(self._next_wait())
            self._wake.clear()

    # ---------------- one round
    def build(self):
        """The Bundle of the current URDF (raises _Stop when there is nothing to send)."""
        try:
            args = parse_args(self.args_text)
            source = resolve_source(self.spec, self.packages)
            if source is None:
                raise _Stop('off')
            if source == AUTO:
                text, base_dir = self._description, None
                if not text:
                    raise _Stop('waiting')      # nothing on /robot_description yet
            else:
                try:
                    text, self._watch = expand(source, args, run=self.run)
                except UrdfSyncError:
                    self._watch = self._watch or [source]     # a fix to the file is noticed
                    raise
                base_dir = os.path.dirname(source)
            bundle = build_bundle(text, self.packages, base_dir)
            # the meshes are watched too (a few hundred stat() calls every 10 s)
            self._watch = list(dict.fromkeys(([] if source == AUTO else self._watch)
                                             + [e.local for e in bundle.files.values() if e.local]))
        except UrdfSyncError as exc:
            self.say(('error', str(exc)), str(exc))
            raise _Stop('error')                  # tried again when the files change
        finally:
            self._fingerprint = self._fingerprint_now() if self._watch else None
        for message in bundle.left_out:
            self.say(('left_out', message), f'Left out of the robot model: {message}')
        return bundle

    def sync_once(self):
        bundle = self.build()
        for note in bundle.notes:
            self.say(('note', note), note)
        state = self.load_state()
        bundle = self._without_refused_files(bundle, state)
        refused = state.get('refused') if isinstance(state.get('refused'), dict) else None
        if refused and refused.get('hash') == bundle.hash:
            self.log_once(('refused_set', bundle.hash), f'Robot model {bundle.name} is offered again when its URDF or '
                                                        'a mesh changes (the website did not take this version).')
            return 'refused'
        if bundle.hash == self._acked and bundle.hash == state.get('hash') and self._ack_fresh(self.clock()):
            self.log_once(('unchanged', bundle.hash), f'Robot model {bundle.name} is unchanged since it was last sent.')
            return 'unchanged'
        size = offer_bytes(bundle)
        if size > OFFER_MAX_BYTES:            # the website would refuse it (413): tried again when the files change
            self.say(('offer_size', bundle.hash), offer_too_large(bundle, size))
            raise _Stop('error')
        # each mesh the website refuses is left out and the rest offered again (at most every file once)
        for _attempt in range(len(bundle.files)):
            try:
                return self._round(bundle)
            except _FileRefused as refused_file:
                if refused_file.path == bundle.main:
                    self._refuse_set(bundle, f'{bundle.main}: {refused_file.message}')
                entry = bundle.files[refused_file.path]
                files = dict(self.load_state().get('refused_files') or {})
                files[refused_file.path] = {'sha256': entry.sha256, 'message': refused_file.message[:300],
                                            'at': time.time()}
                self.save_state(refused_files=files)
                self.log_once(('refused_file', refused_file.path, entry.sha256),
                              f'Left out of the robot model: {refused_file.path}: the website refused it '
                              f'({refused_file.message}). It is sent again when the file changes.')
                bundle = bundle.without([refused_file.path])
            except _SetRefused as refused_set:
                self._refuse_set(bundle, refused_set.message)
        raise _Stop('error', self._fail_wait())

    def _without_refused_files(self, bundle, state):
        """The bundle without the files the website refused before, while they are unchanged (same path and
        sha256); entries of files that changed or are gone are forgotten."""
        saved = state.get('refused_files') if isinstance(state.get('refused_files'), dict) else {}
        keep = {path: item for path, item in saved.items()
                if isinstance(item, dict) and path in bundle.files and path != bundle.main
                and bundle.files[path].sha256 == item.get('sha256')}
        if keep != saved:
            if keep:
                self.save_state(refused_files=keep)
            else:
                self.save_state(drop=('refused_files',))
        for path, item in keep.items():
            self.log_once(('refused_file', path, item.get('sha256')),
                          f'Left out of the robot model: {path}: the website refused it '
                          f'({item.get("message") or "earlier"}). It is sent again when the file changes.')
        return bundle.without(keep)

    def _refuse_set(self, bundle, message):
        """Not offered again until the file set changes (no timed retry: a reconnect does not send it either)."""
        self.save_state(refused={'hash': bundle.hash, 'message': message[:300], 'at': time.time()})
        self.log_once(('refused', bundle.hash), f'The robot model was not sent: {message}')
        raise _Stop('refused', None)

    def _round(self, bundle):
        offer = self._post(OFFER_URL, json_body=bundle.offer(), content=True)
        status = offer.body.get('status') if isinstance(offer.body, dict) else None
        if status == 'same':
            self.save_state(hash=bundle.hash, name=bundle.name, avatar_id=offer.body.get('avatar_id'),
                            version=offer.body.get('version'), at=time.time(), drop=('refused',))
            self._acknowledged(bundle.hash)
            self.log_once(('same', bundle.hash), f'Robot model {bundle.name} is up to date on the website.')
            self._tell('same', offer.body)
            return 'same'
        if status == 'paused':
            self.log_once(('paused', bundle.hash), f'Robot model {bundle.name} was not sent: '
                          f'{offer.body.get("message") or "sync is turned off for it on its page."} '
                          f'Asked again every {PAUSED_RECHECK_S // 60} minutes.')
            self._tell('paused', offer.body)
            raise _Stop('paused', PAUSED_RECHECK_S)
        if status != 'upload' or not isinstance(offer.body.get('sync'), str):
            raise _Stop('error', self._fail_wait())
        self._tell('upload', offer.body)
        sync = offer.body['sync']
        need = bundle.send_order(offer.body.get('need') or [])
        for path in need:
            self._send_file(sync, path, bundle.files[path])
        done = self._post(COMMIT_URL, json_body={'sync': sync})
        body = done.body if isinstance(done.body, dict) else {}
        if body.get('status') != 'applied':
            raise _Stop('error', self._fail_wait())
        self.save_state(hash=bundle.hash, name=bundle.name, avatar_id=body.get('avatar_id'),
                        version=body.get('version'), at=time.time(), drop=('refused',))
        self._acknowledged(bundle.hash)
        self.sent_rounds += 1
        unchanged = len(bundle.files) - len(need)
        version = body.get('version')
        self.log(f'Robot model {bundle.name} synced ({len(need)} file{"s" if len(need) != 1 else ""} sent, '
                 f'{unchanged} unchanged' + (f', version {version}' if version is not None else '') + ').')
        self._tell('applied', body)
        return 'applied'

    def _send_file(self, sync, path, entry):
        name = posixpath.basename(path)
        if entry.data is not None:
            return self._post(FILE_URL, data={'sync': sync, 'path': path},
                              files={'file': (name, entry.data, 'application/octet-stream')}, file_path=path)
        try:
            file = open(os.path.realpath(entry.local), 'rb')
        except OSError:
            raise _Stop('changed', 0.0)           # gone since it was hashed: offer again
        with file:
            return self._post(FILE_URL, data={'sync': sync, 'path': path},
                              files={'file': (name, file, 'application/octet-stream')}, file_path=path)

    def _post(self, path, file_path=None, content=False, **kwargs):
        """The 2xx Answer; anything else ends the round with the right wait (raises _Stop), or for a refusal
        of the files themselves _FileRefused (file_path: this /file's path) / _SetRefused (content: the offer)."""
        try:
            answer = self.http.post(path, **kwargs)
        except _Stop:
            raise
        except Exception as exc:     # requests' ConnectionError, Timeout, ... (never str(exc): no URLs logged)
            wait = self._fail_wait()
            if not self._quiet_now():             # auto mode: the connection's own lines say it already
                self.log(f'Could not reach the website to send the robot model ({type(exc).__name__}); '
                         f'trying again in {wait} s.')
            raise _Stop('offline', wait)
        if answer is None:                        # no website address or credential yet
            self.say('no_credential', 'Waiting for this robot to sign in before sending its robot model.')
            raise _Stop('waiting', WATCH_S)
        if answer.status == 404:
            self._takes(False)
            if self.quiet:
                # the default (auto), on a project that does not take robot models: this one line per start
                self.log_once('not_found', 'Robot model not sent: this project does not take robot models (the '
                                           'website answered 404). Asked again in 24 hours; xparo_urdf:=off stops it.')
            else:
                self.log_once('not_found', 'The website did not take the robot model for this project (404). '
                                           'Trying again in 24 hours.')
            self._tell('not_found', None)
            raise _Stop('not_found', NOT_FOUND_BACKOFF_S)
        if 200 <= answer.status < 300 or answer.status in (400, 402, 403, 409, 413):
            self._takes(True)                     # answers of the robot model endpoints (past the project's gate)
        if 200 <= answer.status < 300:
            return answer
        if answer.status in (429, 503):
            raise _Stop('busy', answer.retry_after or self._fail_wait())
        if answer.code == 'paused':               # turned off on the model's page while this sync ran
            self.log_once(('paused', answer.message), f'The robot model was not sent: {answer.message} '
                                                      f'Asked again every {PAUSED_RECHECK_S // 60} minutes.')
            raise _Stop('paused', PAUSED_RECHECK_S)
        if answer.status in (400, 409) and (answer.code in ROUND_CODES or answer.field == 'sync'):
            self._fails += 1                      # nothing about the files: offer again
            raise _Stop('changed', 0.0 if self._fails <= 3 else self._fail_wait())
        about_project = answer.status in (402, 403) or (answer.status == 413 and answer.code in PROJECT_413_CODES)
        if file_path and answer.status == 413 and answer.code in SET_413_CODES:
            raise _SetRefused(answer.message)     # this set does not fit the model: not until it changes
        if content and answer.status == 413 and answer.code == 'too_large' and not answer.field:
            raise _SetRefused(OFFER_REFUSED_TOO_LARGE)      # the offer's body itself (an older website's cap)
        if file_path and not about_project and (answer.status == 400 or (answer.status == 413 and
                                                                         answer.code in FILE_413_CODES)):
            raise _FileRefused(file_path, answer.message)
        if content and not about_project and answer.status in (400, 413):
            raise _SetRefused(answer.message)
        if answer.status in (400, 402, 403, 413):
            self.log_once(('refused', answer.message), f'The robot model was not sent: {answer.message}')
            raise _Stop('refused', answer.retry_after or REFUSED_BACKOFF_S)
        wait = self._fail_wait()
        if not self._quiet_now():
            self.log(f'The website answered HTTP {answer.status} to the robot model; trying again in {wait} s.')
        raise _Stop('error', wait)
