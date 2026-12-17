"""xparo/urdf_sync.py -- the robot sends its own robot model (xparo_urdf launch parameter).

Pure Python: a fake package tree stands in for ament_index (urdf_sync.Packages(shares=...)), a fake
website stands in for /api/world/robot/urdf/offer|file|commit, and a fake clock drives the 10 s change
watch, the 0-60 s connect jitter and every backoff. The xacro tests use the real xacro when it is
installed (ROS 2 Jazzy: /opt/ros/jazzy/bin/xacro) and are skipped otherwise.
"""
import hashlib
import json
import os
import shutil
import subprocess

import pytest

from xparo import urdf_sync
from xparo.urdf_sync import Packages, UrdfSync, UrdfSyncError

TOKEN = 'cred-SECRET-0123456789'


def sha(data):
    return hashlib.sha256(data).hexdigest()


# ------------------------------------------------------------------ fixtures

URDF = """<?xml version="1.0"?>
<!-- a comment that never reaches the website -->
<robot name="Arm Bot">
  <link name="base">
    <visual><geometry><mesh filename="package://my_robot/meshes/base.stl"/></geometry></visual>
    <collision><geometry><mesh filename="package://my_robot/meshes/base_collision.stl"/></geometry></collision>
  </link>
  <link name="arm">
    <visual><geometry><mesh filename="{share}/meshes/arm.dae"/></geometry></visual>
  </link>
  <link name="hand">
    <visual><geometry><mesh filename="file://{outside}/hand.obj"/></geometry></visual>
  </link>
  <link name="wheel">
    <visual><geometry><mesh filename="package://my_robot/meshes/wheel.gltf"/></geometry></visual>
  </link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="arm"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
</robot>
"""

XACRO_MAIN = """<?xml version="1.0"?>
<robot name="xbot" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="color" default="red"/>
  <xacro:include filename="$(find my_robot)/urdf/parts.xacro"/>
  <link name="base">
    <visual><geometry><mesh filename="package://my_robot/meshes/base.stl"/></geometry>
      <material name="$(arg color)"/></visual>
  </link>
  <xacro:part name="top"/>
</robot>
"""

XACRO_PARTS = """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="part" params="name">
    <link name="${name}"/>
  </xacro:macro>
</robot>
"""


@pytest.fixture
def tree(tmp_path):
    """install/share/my_robot with meshes + URDFs, an outside folder, and a secret file."""
    share = tmp_path / 'install' / 'share' / 'my_robot'
    (share / 'meshes').mkdir(parents=True)
    (share / 'urdf').mkdir()
    outside = tmp_path / 'elsewhere'
    outside.mkdir()
    (share / 'meshes' / 'base.stl').write_bytes(b'solid base\nendsolid base\n')
    (share / 'meshes' / 'base_collision.stl').write_bytes(b'solid c\nendsolid c\n')
    (share / 'meshes' / 'arm.dae').write_bytes(b'<COLLADA/>')
    (share / 'meshes' / 'wheel.gltf').write_text(json.dumps(
        {'asset': {'version': '2.0'}, 'buffers': [{'uri': 'wheel.bin', 'byteLength': 4},
                                                  {'uri': 'data:application/octet-stream;base64,AAAA'}]}))
    (share / 'meshes' / 'wheel.bin').write_bytes(b'\x00\x01\x02\x03')
    (outside / 'hand.obj').write_bytes(b'v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n')
    (tmp_path / 'secret.txt').write_text('ssh key')
    urdf = share / 'urdf' / 'arm.urdf'
    urdf.write_text(URDF.format(share=share, outside=outside))
    (share / 'urdf' / 'xbot.urdf.xacro').write_text(XACRO_MAIN)
    (share / 'urdf' / 'parts.xacro').write_text(XACRO_PARTS)
    return {'root': tmp_path, 'share': share, 'outside': outside, 'urdf': urdf,
            'packages': Packages(shares={'my_robot': str(share)})}


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class FakeResponse:
    def __init__(self, status, body=None, headers=None):
        self.status_code, self._body, self.headers = status, body, headers or {}

    def json(self):
        if self._body is None:
            raise ValueError('no json')
        return self._body


class FakeSite:
    """The website's three robot endpoints, in memory (the same rules as apps/world/robot_sync)."""

    def __init__(self):
        self.stored = {}         # path -> sha
        self.hash = None
        self.version = 0
        self.pending = None
        self.calls = []          # (endpoint, payload summary)
        self.headers = []
        self.script = []         # queued FakeResponses answered before the real logic
        self.refuse = {}         # path -> FakeResponse the file endpoint answers for it (a content refusal)

    def post(self, url, json=None, data=None, files=None, headers=None, timeout=None, allow_redirects=None):
        endpoint = url.rsplit('/', 1)[-1]
        self.headers.append(dict(headers or {}))
        if self.script:
            self.calls.append((endpoint, None))
            answer = self.script.pop(0)
            if isinstance(answer, Exception):
                raise answer
            return answer
        if endpoint == 'offer':
            self.calls.append(('offer', json['hash']))
            manifest = {f['path']: f['sha256'] for f in json['files']}
            assert urdf_sync.set_hash(manifest.items()) == json['hash']
            assert json['main'] in manifest and set(json['visual']) <= set(manifest)
            if json['hash'] == self.hash:
                return FakeResponse(200, {'status': 'same', 'avatar_id': 'a1', 'version': self.version})
            self.pending = {'manifest': manifest, 'got': {}, 'hash': json['hash'], 'visual': json['visual']}
            need = [p for p, s in manifest.items() if self.stored.get(p) != s]
            return FakeResponse(200, {'status': 'upload', 'sync': 's1', 'need': need, 'avatar_id': 'a1'})
        if endpoint == 'file':
            name, payload, _ctype = files['file']
            body = payload if isinstance(payload, bytes) else payload.read()
            self.calls.append(('file', data['path']))
            assert data['sync'] == 's1' and name == data['path'].rsplit('/', 1)[-1]
            if data['path'] in self.refuse:
                return self.refuse[data['path']]
            if self.pending['manifest'].get(data['path']) != sha(body):
                return FakeResponse(400, {'code': 'changed', 'error': 'changed'})
            self.pending['got'][data['path']] = body
            return FakeResponse(201, {'file': {'path': data['path']}})
        if endpoint == 'commit':
            self.calls.append(('commit', json['sync']))
            missing = [p for p, s in self.pending['manifest'].items()
                       if self.stored.get(p) != s and p not in self.pending['got']]
            if missing:
                return FakeResponse(409, {'code': 'incomplete', 'missing': missing})
            self.stored = dict(self.pending['manifest'])
            self.hash = self.pending['hash']
            self.version += 1
            return FakeResponse(200, {'status': 'applied', 'avatar_id': 'a1', 'version': self.version})
        raise AssertionError(url)

    def endpoints(self):
        return [c[0] for c in self.calls]


def make_sync(tree, site, spec=None, clock=None, logs=None, auth=lambda: f'RobotToken {TOKEN}', args=''):
    state = tree['root'] / 'tmp' / 'xparo' / 'proj-1'
    return UrdfSync(spec if spec is not None else str(tree['urdf']), args, str(state),
                    base_url='http://127.0.0.1:8771', auth=auth, packages=tree['packages'], session=site,
                    clock=clock or Clock(), rng=lambda: 0.0, log=(logs.append if logs is not None else lambda m: None))


# ------------------------------------------------------------------ hash, args, source

def test_set_hash_is_the_websites_formula():
    a, b = '1' * 64, '2' * 64
    expected = hashlib.sha256(f'm/a.stl\t{a}\nurdf/r.urdf\t{b}\n'.encode()).hexdigest()
    assert urdf_sync.set_hash([('urdf/r.urdf', b), ('m/a.stl', a)]) == expected
    assert urdf_sync.set_hash([('m/a.stl', a), ('urdf/r.urdf', b)]) == expected


def test_parse_args():
    assert urdf_sync.parse_args('') == []
    assert urdf_sync.parse_args('a:=1  b:="two words"') == ['a:=1', 'b:=two words']
    with pytest.raises(UrdfSyncError):
        urdf_sync.parse_args('nocolon')
    with pytest.raises(UrdfSyncError):
        urdf_sync.parse_args('a:="unclosed')


def test_resolve_source(tree):
    packages = tree['packages']
    assert urdf_sync.resolve_source('', packages) is None
    assert urdf_sync.resolve_source('  ', packages) is None
    assert urdf_sync.resolve_source('auto', packages) == 'auto'
    assert urdf_sync.resolve_source('package://my_robot/urdf/arm.urdf', packages) == str(tree['urdf'])
    assert urdf_sync.resolve_source(f'file://{tree["urdf"]}', packages) == str(tree['urdf'])
    with pytest.raises(UrdfSyncError, match='not installed'):
        urdf_sync.resolve_source('package://nope/robot.urdf', packages)
    with pytest.raises(UrdfSyncError, match='not a file'):
        urdf_sync.resolve_source(str(tree['root'] / 'missing.urdf'), packages)


# ------------------------------------------------------------------ xacro expansion

def _xacro_available():
    if shutil.which('xacro'):
        return True
    try:
        import xacro  # noqa: F401
        return True
    except ImportError:
        return False


def test_plain_urdf_needs_no_subprocess(tree):
    def run(*a, **k):
        raise AssertionError('no subprocess for a plain .urdf')
    text, watch = urdf_sync.expand(str(tree['urdf']), [], run=run)
    assert '<robot name="Arm Bot">' in text and watch == [str(tree['urdf'])]


@pytest.mark.skipif(not _xacro_available(), reason='xacro is not installed')
def test_xacro_expands_with_args_and_reports_its_includes(tree, monkeypatch):
    # $(find my_robot) inside xacro needs the package on the ament index: point AMENT_PREFIX_PATH at
    # the fake install tree (needs share/ament_index/resource_index/packages/my_robot)
    index = tree['root'] / 'install' / 'share' / 'ament_index' / 'resource_index' / 'packages'
    index.mkdir(parents=True)
    (index / 'my_robot').write_text('')
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tree['root'] / 'install'))
    main = str(tree['share'] / 'urdf' / 'xbot.urdf.xacro')
    text, watch = urdf_sync.expand(main, ['color:=blue'])
    assert 'name="blue"' in text and '<link name="top"' in text and 'xacro:' not in text
    assert watch[0] == main
    assert any(p.endswith('parts.xacro') for p in watch[1:])
    bundle = urdf_sync.build_bundle(text, tree['packages'], os.path.dirname(main))
    assert bundle.name == 'xbot' and bundle.main == 'urdf/xbot.urdf'
    assert set(bundle.files) == {'urdf/xbot.urdf', 'my_robot/meshes/base.stl'}


def test_xacro_timeout_failure_and_missing_tool_are_plain_errors(tree):
    main = str(tree['share'] / 'urdf' / 'xbot.urdf.xacro')

    def timeout(cmd, **kwargs):
        assert kwargs['timeout'] == urdf_sync.XACRO_TIMEOUT_S
        raise subprocess.TimeoutExpired(cmd, kwargs['timeout'])
    with pytest.raises(UrdfSyncError, match='longer than 30 s'):
        urdf_sync.expand(main, [], run=timeout)

    def fails(cmd, **kwargs):
        return subprocess.CompletedProcess(cmd, 2, '', 'warning\nerror: No such file: parts.xacro\n')
    with pytest.raises(UrdfSyncError, match='No such file: parts.xacro'):
        urdf_sync.expand(main, [], run=fails)

    def missing(cmd, **kwargs):
        raise FileNotFoundError(2, 'No such file or directory')
    with pytest.raises(UrdfSyncError, match='apt install'):
        urdf_sync.expand(main, [], run=missing)


# ------------------------------------------------------------------ meshes

def test_mesh_resolution(tree):
    text = tree['urdf'].read_text()
    bundle = urdf_sync.build_bundle(text, tree['packages'], str(tree['urdf'].parent))
    hand = tree['outside'] / 'hand.obj'
    hand_path = f'xparo_meshes/{sha(hand.read_bytes())[:8]}_hand.obj'
    assert set(bundle.files) == {
        'urdf/Arm_Bot.urdf',
        'my_robot/meshes/base.stl',             # package:// -> pkg/rel, filename unchanged
        'my_robot/meshes/base_collision.stl',
        'my_robot/meshes/arm.dae',              # absolute inside the share folder -> back to package://
        hand_path,                              # outside any package -> xparo_meshes/<sha8>_<name>
        'my_robot/meshes/wheel.gltf',
        'my_robot/meshes/wheel.bin',            # the glTF's buffer (the data: one stays embedded)
    }
    assert bundle.main == 'urdf/Arm_Bot.urdf'
    main = bundle.files[bundle.main].data.decode()
    assert 'package://my_robot/meshes/base.stl' in main
    assert 'filename="package://my_robot/meshes/arm.dae"' in main
    assert f'filename="package://{hand_path}"' in main
    assert 'comment' not in main and str(tree['root']) not in main
    # the ghost (visual) set: no collision-only mesh
    assert 'my_robot/meshes/base_collision.stl' not in bundle.visual
    assert {'urdf/Arm_Bot.urdf', 'my_robot/meshes/wheel.bin', hand_path} <= set(bundle.visual)
    for path, entry in bundle.files.items():
        if entry.local:
            assert entry.sha256 == sha(open(entry.local, 'rb').read()) and entry.size == os.path.getsize(entry.local)
    # deterministic: the same files give the same hash
    again = urdf_sync.build_bundle(text, tree['packages'], str(tree['urdf'].parent))
    assert again.hash == bundle.hash and again.files[again.main].data == bundle.files[bundle.main].data
    offer = bundle.offer()
    assert offer['hash'] == urdf_sync.set_hash((f['path'], f['sha256']) for f in offer['files'])


def _one_mesh(filename):
    return f'<robot name="r"><link name="l"><visual><geometry><mesh filename="{filename}"/></geometry>' \
           f'</visual></link></robot>'


def test_only_mesh_files_are_ever_read(tree):
    root, share = tree['root'], tree['share']
    os.symlink(root / 'secret.txt', share / 'meshes' / 'evil.stl')          # mesh name, other target
    os.symlink(share / 'meshes' / 'base.stl', share / 'meshes' / 'linked.stl')  # colcon --symlink-install
    (share / 'meshes' / 'folder.stl').mkdir()
    cases = {
        str(root / 'secret.txt'): 'not a mesh file',
        'package://my_robot/meshes/evil.stl': 'not a mesh file',
        'package://my_robot/../../../secret.txt': 'outside its package',
        'package://my_robot/meshes/folder.stl': 'not a regular file',
        'package://my_robot/meshes/missing.stl': 'file not found',
        'package://other_pkg/m.stl': 'not installed',
        'http://example.com/m.stl': 'cannot resolve',
        '$(find my_robot)/meshes/base.stl': 'cannot resolve',
        'package://my_robot/meshes/.hidden.stl': None,
    }
    (share / 'meshes' / '.hidden.stl').write_bytes(b'solid h\n')
    for ref, why in cases.items():
        bundle = urdf_sync.build_bundle(_one_mesh(ref), tree['packages'])
        assert list(bundle.files) == ['urdf/r.urdf'], ref
        assert len(bundle.left_out) == 1 and (why is None or why in bundle.left_out[0]), (ref, bundle.left_out)
    linked = urdf_sync.build_bundle(_one_mesh('package://my_robot/meshes/linked.stl'), tree['packages'])
    assert 'my_robot/meshes/linked.stl' in linked.files


def test_caps(tree, monkeypatch):
    share = tree['share']
    (share / 'meshes' / 'big.stl').write_bytes(b'x' * 2000)
    monkeypatch.setattr(urdf_sync, 'MAX_MESH_BYTES', 1000)
    bundle = urdf_sync.build_bundle(_one_mesh('package://my_robot/meshes/big.stl'), tree['packages'])
    assert list(bundle.files) == ['urdf/r.urdf'] and 'larger than' in bundle.left_out[0]
    monkeypatch.setattr(urdf_sync, 'MAX_MESH_BYTES', 25 * urdf_sync.MiB)

    # file count: one place stays for the URDF
    for i in range(5):
        (share / 'meshes' / f'm{i}.stl').write_bytes(b'solid %d\n' % i)
    many = '<robot name="r"><link name="l">' + ''.join(
        f'<visual><geometry><mesh filename="package://my_robot/meshes/m{i}.stl"/></geometry></visual>'
        for i in range(5)) + '</link></robot>'
    monkeypatch.setattr(urdf_sync, 'MAX_FILES', 4)
    bundle = urdf_sync.build_bundle(many, tree['packages'])
    assert len(bundle.files) == 4 and sum('more than 4 files' in m for m in bundle.left_out) == 2
    monkeypatch.setattr(urdf_sync, 'MAX_FILES', 1000)

    # total bytes (the URDF's 2 MB is kept free)
    monkeypatch.setattr(urdf_sync, 'MAX_TOTAL_BYTES', urdf_sync.MAX_TEXT_BYTES + 20)
    bundle = urdf_sync.build_bundle(many, tree['packages'])
    assert len(bundle.files) == 3 and any('would pass' in m for m in bundle.left_out)
    monkeypatch.setattr(urdf_sync, 'MAX_TOTAL_BYTES', 150 * urdf_sync.MiB)

    # a .gltf is a text file on the website: 2 MB
    assert urdf_sync._cap('a.gltf') == urdf_sync.MAX_TEXT_BYTES and urdf_sync._cap('a.glb') == 25 * urdf_sync.MiB
    # the expanded URDF itself
    huge = '<robot name="r">' + '<link name="l"/>' * 200000 + '</robot>'
    with pytest.raises(UrdfSyncError, match='larger than 2 MB'):
        urdf_sync.build_bundle(huge, tree['packages'])
    for bad, why in (('<robot', 'not valid XML'), ('<sdf/>', 'does not start with <robot>'),
                     ('<robot/>', 'no <robot name')):
        with pytest.raises(UrdfSyncError, match=why):
            urdf_sync.build_bundle(bad, tree['packages'])


# ------------------------------------------------------------------ the sync

def test_upload_once_then_only_when_changed(tree):
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    assert sync.step() == 'idle' and site.calls == []        # not connected yet: nothing
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    assert site.endpoints()[0] == 'offer' and site.endpoints()[-1] == 'commit'
    sent = [c[1] for c in site.calls if c[0] == 'file']
    assert sent[-1] == 'urdf/Arm_Bot.urdf' and len(sent) == 7    # meshes first, the URDF last
    assert all(h['Authorization'] == f'RobotToken {TOKEN}' for h in site.headers)
    state = json.loads((tree['root'] / 'tmp' / 'xparo' / 'proj-1' / 'urdf_sync.json').read_text())
    assert state['hash'] == site.hash and state['version'] == 1
    assert any('Robot model Arm Bot synced (7 files sent, 0 unchanged, version 1)' in m for m in logs)

    # unchanged: the 10 s watch finds nothing, a reconnect finds the acked hash -> no request at all
    clock.t += 11
    assert sync.step() == 'idle'
    sync.kick(jitter=False)
    assert sync.step() == 'unchanged'
    assert len(site.calls) == 9

    # a mesh changes: noticed by the 10 s watch, only that file is sent
    (tree['share'] / 'meshes' / 'arm.dae').write_bytes(b'<COLLADA version="2"/>')
    clock.t += 5
    assert sync.step() == 'idle'                              # not 10 s since the last check yet
    clock.t += 6
    assert sync.step() == 'applied'
    assert [c for c in site.calls[9:] if c[0] == 'file'] == [('file', 'my_robot/meshes/arm.dae')]
    assert site.version == 2 and sync.sent_rounds == 2
    assert all(TOKEN not in m for m in logs)


def test_the_urdf_itself_changing_is_noticed(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, clock=clock)
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    text = tree['urdf'].read_text().replace('upper="1"', 'upper="2"')
    tree['urdf'].write_text(text)
    os.utime(tree['urdf'], ns=(1, 1))
    clock.t += 10
    assert sync.step() == 'applied'
    assert [c for c in site.calls[9:] if c[0] == 'file'] == [('file', 'urdf/Arm_Bot.urdf')]


def test_connect_jitter(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, clock=clock)
    sync.rng = lambda: 0.5
    sync.kick()
    assert sync.step() == 'idle'
    clock.t += 29.9
    assert sync.step() == 'idle' and site.calls == []
    clock.t += 0.2
    assert sync.step() == 'applied'


def test_same_and_paused(tree):
    site, clock, logs = FakeSite(), Clock(), []
    first = make_sync(tree, site, clock=clock)
    first.kick(jitter=False)
    first.step()
    # another robot (fresh state) with the same files: the website says 'same', nothing is sent
    other_state = tree['root'] / 'tmp' / 'xparo' / 'proj-1' / 'urdf_sync.json'
    other_state.unlink()
    second = make_sync(tree, site, clock=clock, logs=logs)
    second.kick(jitter=False)
    assert second.step() == 'same' and site.endpoints()[-1] == 'offer'
    assert json.loads(other_state.read_text())['hash'] == site.hash

    other_state.unlink()
    site.script = [FakeResponse(200, {'status': 'paused', 'message': 'Sync is turned off for this robot model on its page.'})]
    third = make_sync(tree, site, clock=clock, logs=logs)
    third.kick(jitter=False)
    assert third.step() == 'paused'
    assert any('turned off' in m for m in logs)
    assert third._retry_at - clock.t <= urdf_sync.PAUSED_RECHECK_S <= 600     # asked again within 10 minutes (r2: an hour)


def test_a_new_run_offers_once_and_a_deleted_model_comes_back(tree):
    """The saved hash only quiets reconnects within one run: a restart offers once ('same', no upload),
    so a model deleted on its page (offer -> 'paused' until its sync is turned back on) comes back."""
    site, clock, logs = FakeSite(), Clock(), []
    first = make_sync(tree, site, clock=clock)
    first.kick(jitter=False)
    assert first.step() == 'applied' and len(site.calls) == 9
    first.kick(jitter=False)
    assert first.step() == 'unchanged' and len(site.calls) == 9          # a reconnect: nothing sent

    # restart with the saved state: one offer, answered 'same', no file, no commit
    restarted = make_sync(tree, site, clock=clock, logs=logs)
    restarted.kick(jitter=False)
    assert restarted.step() == 'same' and site.endpoints()[9:] == ['offer']
    restarted.kick(jitter=False)
    assert restarted.step() == 'unchanged' and len(site.calls) == 10
    assert any('up to date on the website' in m for m in logs)

    # the model is deleted on its page: the next run hears 'paused' and keeps asking (state unchanged)
    site.stored, site.hash = {}, None
    site.script = [FakeResponse(200, {'status': 'paused', 'reason': 'deleted', 'message': 'deleted on its page'})]
    later = make_sync(tree, site, clock=clock, logs=logs)
    later.kick(jitter=False)
    assert later.step() == 'paused'
    # ... turned back on: within minutes the same run sends the whole model again
    clock.t += urdf_sync.PAUSED_RECHECK_S + 1
    assert later.step() == 'applied'
    assert len([c for c in site.calls[11:] if c[0] == 'file']) == 7 and site.hash is not None


def test_backoff_retry_after_and_404(tree):
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    site.script = [FakeResponse(503, {'code': 'busy'}, {'Retry-After': '2'})]
    assert sync.step() == 'busy' and sync._retry_at == clock.t + 2
    clock.t += 1
    assert sync.step() == 'idle'
    site.script = [FakeResponse(429, {'code': 'rate_limited'}, {'Retry-After': '120'})]
    clock.t += 1
    assert sync.step() == 'busy' and sync._retry_at == clock.t + 120

    import requests
    clock.t += 120
    site.script = [requests.ConnectionError(f'http://127.0.0.1:8771 failed {TOKEN}')]
    assert sync.step() == 'offline'
    first_wait = sync._retry_at - clock.t
    clock.t += first_wait
    site.script = [requests.Timeout('slow')]
    assert sync.step() == 'offline'
    assert sync._retry_at - clock.t > first_wait                # exponential

    clock.t = sync._retry_at
    site.script = [FakeResponse(404, None), FakeResponse(404, None)]
    assert sync.step() == 'not_found' and sync._retry_at - clock.t == 24 * 3600
    clock.t = sync._retry_at
    assert sync.step() == 'not_found'
    said = [m for m in logs if '404' in m]
    assert len(said) == 1 and 'beta' not in said[0].lower()   # once, no beta wording
    assert all(TOKEN not in m for m in logs)                   # never a token, not even from an exception

    clock.t = sync._retry_at
    assert sync.step() == 'applied'                            # and it recovers


def test_refusals_are_logged_in_plain_words(tree):
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    site.script = [FakeResponse(402, {'code': 'credits', 'error': 'This project is out of storage credits.'})]
    assert sync.step() == 'refused'
    assert any('out of storage credits' in m for m in logs)
    clock.t = sync._retry_at
    site.script = [FakeResponse(413, {'code': 'avatar_full', 'error': 'This robot model is full.'})]
    assert sync.step() == 'refused' and any('model is full' in m for m in logs)


def test_a_file_changing_mid_sync_offers_again(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, clock=clock)
    sync.kick(jitter=False)
    site.script = [FakeResponse(200, {'status': 'upload', 'sync': 's1', 'need': ['my_robot/meshes/base.stl']}),
                   FakeResponse(400, {'code': 'changed', 'error': 'changed'})]
    assert sync.step() == 'changed'
    assert sync.step() == 'applied'                            # offered again right away


def test_no_credential_yet_waits(tree):
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs, auth=lambda: None)
    sync.kick(jitter=False)
    assert sync.step() == 'waiting' and site.calls == []


def test_a_broken_urdf_is_logged_once_and_retried_when_fixed(tree):
    site, clock, logs = FakeSite(), Clock(), []
    good = tree['urdf'].read_text()
    tree['urdf'].write_text('<robot name="x"><link></robot>')
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'error' and site.calls == []
    clock.t += 10
    assert sync.step() == 'idle'
    assert sum('not valid XML' in m for m in logs) == 1
    tree['urdf'].write_text(good)
    os.utime(tree['urdf'], ns=(5, 5))
    clock.t += 10
    assert sync.step() == 'applied'


def test_auto_mode_reads_robot_description(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, spec='auto', clock=clock)
    sync.kick(jitter=False)
    assert sync.step() == 'waiting' and site.calls == []
    sync.on_robot_description(_one_mesh('package://my_robot/meshes/base.stl'))
    assert sync.step() == 'applied'
    assert set(site.stored) == {'urdf/r.urdf', 'my_robot/meshes/base.stl'}
    sync.on_robot_description(_one_mesh('package://my_robot/meshes/base.stl'))   # the same text again
    assert sync.step() == 'idle'
    sync.on_robot_description(_one_mesh('package://my_robot/meshes/arm.dae'))
    assert sync.step() == 'applied' and 'my_robot/meshes/arm.dae' in site.stored


def test_a_new_robot_description_during_a_sync_is_not_lost(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, spec='auto', clock=clock)
    sync.kick(jitter=False)
    sync.on_robot_description(_one_mesh('package://my_robot/meshes/base.stl'))
    real_post = site.post

    def post(url, **kwargs):
        if url.endswith('/commit'):        # a new description arrives while this sync runs
            sync.on_robot_description(_one_mesh('package://my_robot/meshes/arm.dae'))
        return real_post(url, **kwargs)
    site.post = post
    assert sync.step() == 'applied' and 'my_robot/meshes/base.stl' in site.stored
    site.post = real_post
    assert sync.step() == 'applied' and 'my_robot/meshes/arm.dae' in site.stored


def test_xacro_args_reach_xacro(tree):
    seen = []

    def run(cmd, **kwargs):
        seen.append(cmd)
        if '--deps' in cmd:
            return subprocess.CompletedProcess(cmd, 0, str(tree['share'] / 'urdf' / 'parts.xacro'), '')
        return subprocess.CompletedProcess(cmd, 0, _one_mesh('package://my_robot/meshes/base.stl'), '')
    site = FakeSite()
    sync = make_sync(tree, site, spec='package://my_robot/urdf/xbot.urdf.xacro', args='color:=blue')
    sync.run = run
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    assert seen[0][-2:] == [str(tree['share'] / 'urdf' / 'xbot.urdf.xacro'), 'color:=blue']
    assert '--deps' in seen[1]
    assert str(tree['share'] / 'urdf' / 'parts.xacro') in sync._watch


# ------------------------------------------------------------------ the engine and the launch

def _engine(tmp_path, **kwargs):
    from xparo.engine import Engine
    kwargs.setdefault('connection_type', 'offline')
    engine = Engine('secret', 'proj-urdf-test', **kwargs)
    engine.tmp_folder = str(tmp_path)
    engine.xparo_credential_path = str(tmp_path / 'credential.json')
    return engine


def test_engine_without_the_parameter_never_syncs(tmp_path):
    engine = _engine(tmp_path)
    assert engine.setup_urdf_sync('') is None and engine.urdf_sync is None
    assert engine.setup_urdf_sync('   ') is None
    from unittest.mock import patch
    with patch.object(engine.local_database, 'dashboard_receive'):
        engine.send_initial_data()        # no crash, nothing to kick
    assert not os.path.exists(tmp_path / 'xparo' / 'proj-urdf-test' / 'urdf_sync.json')


def test_engine_setup_and_kick(tree, tmp_path):
    from unittest.mock import patch
    engine = _engine(tmp_path)
    sync = engine.setup_urdf_sync(str(tree['urdf']), 'a:=1')
    try:
        assert sync is engine.urdf_sync and sync.spec == str(tree['urdf']) and sync.args_text == 'a:=1'
        assert sync.state_path == os.path.join(str(tmp_path), 'xparo', 'proj-urdf-test', 'urdf_sync.json')
        assert sync._thread is not None and sync._thread.daemon
        with patch.object(sync, 'kick') as kick, patch.object(engine.local_database, 'dashboard_receive'):
            engine.send_initial_data()
        kick.assert_called_once_with()
    finally:
        sync.stop()


def test_engine_auth_header(tmp_path):
    engine = _engine(tmp_path)
    assert engine._urdf_sync_auth() is None
    engine.local_database.orchestrator = type('O', (), {'API_TOKEN': 'xpu1.r.sig'})()
    assert engine._urdf_sync_auth() == 'Token xpu1.r.sig'
    engine._persist_credential('robot-cred')
    assert engine._urdf_sync_auth() == 'RobotToken robot-cred'


def test_tethered_transport_skips_the_sync(tmp_path, tree):
    engine = _engine(tmp_path)
    engine.transport = type('TetheredTcpTransport', (), {})()
    assert engine.setup_urdf_sync(str(tree['urdf'])) is None and engine.urdf_sync is None


HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))


def test_the_launch_file_declares_and_passes_the_parameters(tmp_path, monkeypatch):
    pytest.importorskip("launch_ros")  # the launch file needs ROS 2
    import importlib.util
    spec = importlib.util.spec_from_file_location('xparo_launch_urdf_test', os.path.join(PKG, 'launch', 'xparo_launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # xparo is not colcon-built in this sandbox: its share folder is a temp folder here
    monkeypatch.setattr(module, 'get_package_share_directory', lambda pkg: str(tmp_path))
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    description = module.generate_launch_description()
    declared = {e.name: e for e in description.entities if isinstance(e, DeclareLaunchArgument)}
    from launch import LaunchContext
    from launch.utilities import perform_substitutions
    # /robot_description by default (WF1 phase 1); the default is a LaunchConfiguration, so it is evaluated
    for name, default in (('xparo_urdf', 'auto'), ('xparo_urdf_args', '')):
        assert name in declared
        assert perform_substitutions(LaunchContext(), declared[name].default_value) == default
    node = next(e for e in description.entities if isinstance(e, Node)
                and getattr(e, 'node_executable', getattr(e, '_Node__node_executable', None)) == 'xparo_ros')  # Foxy: no property
    passed = set()
    for params in node._Node__parameters:
        for key in params:
            passed.add(''.join(getattr(s, 'text', '') for s in key) if isinstance(key, tuple) else str(key))
    assert {'xparo_urdf', 'xparo_urdf_args'} <= passed


def test_the_node_reads_the_parameters_and_sets_up_before_connect():
    source = open(os.path.join(PKG, 'xparo', 'xparo_ros.py'), encoding='utf-8').read()
    assert 'declare_text_parameter(self, "xparo_urdf", xparo_config.get("xparo_urdf", "auto"))' in source
    assert 'xparo_config.get("xparo_urdf_args", "")' in source
    assert source.index('setup_urdf_sync(') < source.index('self.xparo_engine.connect()')
    package = open(os.path.join(PKG, 'package.xml'), encoding='utf-8').read()
    assert '<exec_depend>xacro</exec_depend>' in package


# ------------------------------------------------------------------ review round 1 (W5U r1 findings)

def _state(tree):
    return json.loads((tree['root'] / 'tmp' / 'xparo' / 'proj-1' / 'urdf_sync.json').read_text())


BAD_DAE = FakeResponse(400, {'code': 'bad_content', 'field': 'file', 'error': 'This .dae file is not a COLLADA file.'})


def test_a_mesh_the_website_refuses_is_left_out_and_the_rest_is_synced(tree):
    site, clock, logs = FakeSite(), Clock(), []
    site.refuse['my_robot/meshes/arm.dae'] = BAD_DAE
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    assert 'urdf/Arm_Bot.urdf' in site.stored and 'my_robot/meshes/arm.dae' not in site.stored
    assert len(site.stored) == 6
    assert site.endpoints().count('offer') == 2 and site.endpoints()[-1] == 'commit'
    said = [m for m in logs if 'my_robot/meshes/arm.dae' in m]
    assert len(said) == 1 and 'not a COLLADA file' in said[0], logs         # the path and the website's reason
    dae = sha((tree['share'] / 'meshes' / 'arm.dae').read_bytes())
    assert _state(tree)['refused_files']['my_robot/meshes/arm.dae']['sha256'] == dae
    assert _state(tree)['hash'] == site.hash
    # a reconnect within the hour sends nothing; over hours: one 'same' offer an hour, the mesh is never sent again
    n = len(site.calls)
    clock.t += 60
    sync.kick(jitter=False)
    assert sync.step() == 'unchanged' and len(site.calls) == n
    for _ in range(3):
        clock.t += 3601
        sync.kick(jitter=False)
        assert sync.step() == 'same'
    assert site.endpoints()[n:] == ['offer'] * 3
    n = len(site.calls)
    # a restart: one offer of the set without the refused mesh ('same'), the mesh is never sent again
    restarted = make_sync(tree, site, clock=clock, logs=logs)
    restarted.kick(jitter=False)
    assert restarted.step() == 'same' and site.endpoints()[n:] == ['offer']
    # the mesh changes on the robot: offered and sent again (and no longer listed as refused)
    site.refuse.clear()
    (tree['share'] / 'meshes' / 'arm.dae').write_bytes(b'<COLLADA version="fixed"/>')
    clock.t += 11
    assert restarted.step() == 'applied'
    assert ('file', 'my_robot/meshes/arm.dae') in site.calls[n + 1:]
    assert 'my_robot/meshes/arm.dae' in site.stored
    assert 'my_robot/meshes/arm.dae' not in _state(tree).get('refused_files', {})


def test_a_refused_offer_waits_for_a_change_not_an_hour(tree):
    site, clock, logs = FakeSite(), Clock(), []
    site.script = [FakeResponse(400, {'code': 'bad_input', 'field': 'name', 'error': 'At most 69 characters.'})]
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'refused'
    assert sum('At most 69 characters' in m for m in logs) == 1
    refused_hash = _state(tree)['refused']['hash']
    assert refused_hash == urdf_sync.build_bundle(tree['urdf'].read_text(), tree['packages'],
                                                  str(tree['urdf'].parent)).hash
    n = len(site.calls)
    for _ in range(3):                                         # hours of reconnects: no request at all
        clock.t += 3601
        assert sync.step() == 'idle'
        sync.kick(jitter=False)
        assert sync.step() == 'refused'
    restarted = make_sync(tree, site, clock=clock, logs=logs)
    restarted.kick(jitter=False)
    assert restarted.step() == 'refused'
    assert len(site.calls) == n
    # the URDF changes: offered again
    tree['urdf'].write_text(tree['urdf'].read_text().replace('upper="1"', 'upper="2"'))
    os.utime(tree['urdf'], ns=(7, 7))
    clock.t += 11
    assert restarted.step() == 'applied'
    assert 'refused' not in _state(tree)


def test_a_refused_main_file_refuses_the_whole_set_until_it_changes(tree):
    site, clock, logs = FakeSite(), Clock(), []
    site.refuse['urdf/Arm_Bot.urdf'] = FakeResponse(413, {'code': 'too_many_refs', 'field': 'file',
                                                          'error': 'This robot model names too many files.'})
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'refused'
    assert any('urdf/Arm_Bot.urdf' in m and 'too many files' in m for m in logs), logs
    assert 'hash' in _state(tree)['refused'] and site.endpoints().count('offer') == 1
    n = len(site.calls)
    clock.t += 3601
    sync.kick(jitter=False)
    assert sync.step() == 'refused' and len(site.calls) == n


def test_project_wide_refusals_still_retry_hourly(tree):
    """No credits / a full project can change without the URDF changing: those keep the hourly retry."""
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    site.script = [FakeResponse(413, {'code': 'project_full', 'error': 'This project is full.'})]
    assert sync.step() == 'refused' and sync._retry_at - clock.t == urdf_sync.REFUSED_BACKOFF_S
    assert 'refused' not in _state(tree) if (tree['root'] / 'tmp' / 'xparo' / 'proj-1' / 'urdf_sync.json').exists() \
        else True
    clock.t += urdf_sync.REFUSED_BACKOFF_S
    assert sync.step() == 'applied'


def test_a_file_answered_paused_backs_off_like_an_offer(tree):
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    site.script = [FakeResponse(200, {'status': 'upload', 'sync': 's1', 'need': ['my_robot/meshes/base.stl']}),
                   FakeResponse(409, {'code': 'paused', 'field': 'sync',
                                      'error': 'Sync is turned off for this robot model on its page.'})]
    assert sync.step() == 'paused'
    assert sync._retry_at - clock.t <= urdf_sync.PAUSED_RECHECK_S <= 600      # asked again within 10 minutes (r2: an hour)
    assert any('turned off' in m for m in logs)
    assert site.endpoints() == ['offer', 'file']
    clock.t += urdf_sync.PAUSED_RECHECK_S + 1
    assert sync.step() == 'applied'


# ------------------------------------------------------------------ review round 2

@pytest.mark.parametrize('code', ['avatar_full', 'too_many_files'])
def test_a_file_refused_because_the_model_is_full_refuses_the_set_without_hourly_uploads(tree, code):
    """Finding 1 (robot side): 413 avatar_full / too_many_files on /file is about the whole set (the website counts
    only the files the commit keeps, so the set itself does not fit): not offered again until it changes. Before:
    a generic refusal retried every hour, each time uploading the same (up to 25 MB) mesh again."""
    site, clock, logs = FakeSite(), Clock(), []
    site.refuse['my_robot/meshes/arm.dae'] = FakeResponse(413, {'code': code, 'field': 'file',
                                                                'error': 'This robot model is full.'})
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'refused'
    assert _state(tree)['refused']['hash'] and sum('model is full' in m for m in logs) == 1
    n = len(site.calls)
    for _ in range(3):                                         # hours of reconnects: no request at all
        clock.t += 3601
        sync.kick(jitter=False)
        assert sync.step() == 'refused'
    assert len(site.calls) == n
    site.refuse.clear()                                        # a mesh changes: offered again
    (tree['share'] / 'meshes' / 'base.stl').write_bytes(b'solid base2\nendsolid base2\n')
    clock.t += 11
    assert sync.step() == 'applied'


def test_an_acked_set_is_offered_again_once_an_hour(tree):
    """Finding 3: a model deleted on its page (or its sync turned off) while the robot has nothing to send is never
    told so; the robot asks again once an hour ('same': one offer, nothing sent), so 'Turn sync back on' brings the
    model back within the hour instead of at xparo's next start."""
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, clock=clock)
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    n = len(site.calls)
    clock.t += 1800
    assert sync.step() == 'idle'
    sync.kick(jitter=False)
    assert sync.step() == 'unchanged' and len(site.calls) == n
    clock.t += 1800
    assert sync.step() == 'same' and site.endpoints()[n:] == ['offer']
    # deleted meanwhile: 'paused' (asked every 6 minutes) until turned back on, then the whole model goes again
    site.stored, site.hash = {}, None
    site.script = [FakeResponse(200, {'status': 'paused', 'reason': 'deleted', 'message': 'deleted on its page'})]
    clock.t += 3600
    assert sync.step() == 'paused' and sync._retry_at - clock.t <= urdf_sync.PAUSED_RECHECK_S <= 600
    clock.t += urdf_sync.PAUSED_RECHECK_S + 1
    assert sync.step() == 'applied' and len([c for c in site.calls if c[0] == 'file']) == 14


def test_an_offer_larger_than_the_websites_cap_is_never_sent(tree, monkeypatch):
    """Finding 4: the robot checks its offer (the JSON requests sends) against the website's offer cap and says why
    instead of sending it (the website's 413 used to be stored as a refusal with 'This is too large to send.')."""
    site, clock, logs = FakeSite(), Clock(), []
    sync = make_sync(tree, site, clock=clock, logs=logs)
    bundle = sync.build()
    size = len(json.dumps(bundle.offer()).encode())
    monkeypatch.setattr(urdf_sync, 'OFFER_MAX_BYTES', size - 1, raising=False)
    sync.kick(jitter=False)
    assert sync.step() == 'error'
    assert site.calls == []
    said = [m for m in logs if 'mesh paths' in m]
    assert len(said) == 1 and f'{size:,} bytes' in said[0], logs
    monkeypatch.setattr(urdf_sync, 'OFFER_MAX_BYTES', size)       # exactly at the cap: sent
    (tree['share'] / 'meshes' / 'arm.dae').write_bytes(b'<COLLADA version="2"/>')
    clock.t += 11
    assert sync.step() == 'applied'


def test_an_offer_answered_413_too_large_says_why(tree):
    site, clock, logs = FakeSite(), Clock(), []
    site.script = [FakeResponse(413, {'code': 'too_large', 'error': 'This is too large to send.'})]
    sync = make_sync(tree, site, clock=clock, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'refused'
    assert any('too many or too long mesh paths' in m for m in logs), logs


def test_the_robots_largest_plain_offer_fits_the_offer_cap():
    """1000 files at 400-character ASCII paths, every one visual (the robot's own caps) fit OFFER_MAX_BYTES."""
    stem = '/'.join(c * 119 for c in 'def') + '/'
    files = {stem + f'{i:04d}' + 'g' * 32 + '.stl': urdf_sync.FileEntry(None, None, f'{i:064x}', 157286, True)
             for i in range(urdf_sync.MAX_FILES - 1)}
    files['urdf/' + 'R' * 69 + '.urdf'] = urdf_sync.FileEntry(None, None, 'f' * 64, 2 * 1024 * 1024, True)
    bundle = urdf_sync.Bundle('R' * 69, 'urdf/' + 'R' * 69 + '.urdf', files, [])
    assert {len(p) for p in files} == {400, 79}
    assert urdf_sync.offer_bytes(bundle) <= urdf_sync.OFFER_MAX_BYTES == 1024 * 1024


def test_an_unknown_sync_offers_again(tree):
    site, clock = FakeSite(), Clock()
    sync = make_sync(tree, site, clock=clock)
    sync.kick(jitter=False)
    site.script = [FakeResponse(200, {'status': 'upload', 'sync': 's1', 'need': ['my_robot/meshes/base.stl']}),
                   FakeResponse(400, {'code': 'bad_input', 'field': 'sync',
                                      'error': 'This sync is unknown. Offer the files again.'})]
    assert sync.step() == 'changed'
    assert sync.step() == 'applied'


def test_nfd_file_names_are_sent_in_nfc(tree):
    """macOS copies names decomposed (NFD); the website stores and hashes NFC paths (lint.normalize_path)."""
    import unicodedata
    nfd = 'café.stl'
    nfc = unicodedata.normalize('NFC', nfd)
    assert nfd != nfc
    (tree['share'] / 'meshes' / nfd).write_bytes(b'solid cafe\nendsolid cafe\n')
    outside = tree['outside'] / nfd
    outside.write_bytes(b'solid out\nendsolid out\n')
    text = ('<robot name="r"><link name="a"><visual><geometry><mesh filename="package://my_robot/meshes/'
            f'{nfd}"/></geometry></visual></link><link name="b"><visual><geometry><mesh filename="{outside}"/>'
            '</geometry></visual></link></robot>')
    bundle = urdf_sync.build_bundle(text, tree['packages'])
    out_path = f'xparo_meshes/{sha(outside.read_bytes())[:8]}_{nfc}'
    assert set(bundle.files) == {'urdf/r.urdf', f'my_robot/meshes/{nfc}', out_path}
    assert all(unicodedata.is_normalized('NFC', p) for p in bundle.files)
    main = bundle.files['urdf/r.urdf'].data.decode()
    assert f'package://my_robot/meshes/{nfc}' in main and nfd not in main
    assert bundle.files[f'my_robot/meshes/{nfc}'].sha256 == sha(b'solid cafe\nendsolid cafe\n')
    assert bundle.offer()['hash'] == urdf_sync.set_hash((f['path'], f['sha256']) for f in bundle.offer()['files'])


def test_the_robot_name_is_sent_within_the_websites_rules(tree):
    def name_of(raw):
        return urdf_sync.build_bundle(f'<robot name="{raw}"><link name="l"/></robot>', tree['packages'])
    plain = name_of('Arm Bot')
    assert (plain.name, plain.notes) == ('Arm Bot', [])
    long = name_of('r' * 75)
    assert long.name == 'r' * 69 and any('shortened' in n for n in long.notes)
    wide = name_of('İ' * 69)                           # lower-cases to 138 characters; the key column has 100
    assert len(wide.name.lower()) <= 100 and len(wide.name) <= 69 and wide.name == 'İ' * 50
    bidi = name_of('Rover ‮evil‬ ⁦x⁩')
    assert bidi.name == 'Rover evil x' and not any(c in bidi.name for c in '‪‫‬‭‮⁦⁧⁨⁩')
    with pytest.raises(UrdfSyncError, match='robot name'):
        name_of('‮‬')
    # the main file name follows the sent name, and the log says what was sent
    site, logs = FakeSite(), []
    tree['urdf'].write_text(tree['urdf'].read_text().replace('name="Arm Bot"', f'name="{"x" * 80}"'))
    sync = make_sync(tree, site, logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'applied'
    assert any('shortened' in m for m in logs) and f'urdf/{"x" * 69}.urdf' in site.stored


# ------------------------------------------------------------------ meshes outside every package (W5U review r3, G1)

def _gltf_doc(uri, length, tag):
    """A small glTF 2.0 file whose one buffer is the file `uri` (relative to the .gltf)."""
    return json.dumps({'asset': {'version': '2.0', 'generator': tag},
                       'buffers': [{'uri': uri, 'byteLength': length}],
                       'bufferViews': [{'buffer': 0, 'byteOffset': 0, 'byteLength': length}],
                       'accessors': [{'bufferView': 0, 'componentType': 5126, 'count': length // 12, 'type': 'VEC3',
                                      'min': [0, 0, 0], 'max': [1, 1, 1]}],
                       'meshes': [{'primitives': [{'attributes': {'POSITION': 0}}]}],
                       'nodes': [{'mesh': 0}], 'scenes': [{'nodes': [0]}], 'scene': 0})


def _two_links(name, first, second):
    return (f'<robot name="{name}"><link name="base"><visual><geometry><mesh filename="{first}"/></geometry></visual>'
            f'</link><link name="arm"><visual><geometry><mesh filename="{second}"/></geometry></visual></link>'
            '<joint name="j" type="fixed"><parent link="base"/><child link="arm"/></joint></robot>')


def _sent_refs(bundle):
    import re
    return re.findall(r'filename="package://([^"]+)"', bundle.files[bundle.main].data.decode())


def _buffer_of(bundle, gltf_path, uri='visual.bin'):
    """The file the website resolves the glTF's buffer `uri` to (relative to the glTF, as a loader does)."""
    import posixpath
    return bundle.files.get(posixpath.normpath(posixpath.join(posixpath.dirname(gltf_path), uri)))


def _per_mesh_folders(root, payloads, uri='visual.bin'):
    for folder, data in payloads.items():
        (root / 'meshes' / folder).mkdir(parents=True, exist_ok=True)
        (root / 'meshes' / folder / 'visual.bin').write_bytes(data)
        (root / 'meshes' / folder / 'visual.gltf').write_text(_gltf_doc(uri, len(data), folder))


def test_gltf_meshes_outside_every_package_keep_their_own_buffers(tmp_path):
    """(Review r3 G1) A URDF outside every installed package whose links use meshes/base/visual.gltf + visual.bin and
    meshes/arm/visual.gltf + visual.bin (one folder per mesh, the same file names: a common export layout). Each glTF
    goes into a folder of its own with its buffer beside it, as on disk, so each resolves to its own bytes. (Before:
    both buffers went to xparo_meshes/visual.bin, the arm's was left out and its glTF drew the base's bytes.)"""
    root = tmp_path / 'robot'
    payloads = {'base': b'\0' * 36, 'arm': bytes(range(72))}
    _per_mesh_folders(root, payloads)
    text = _two_links('GlbBot', 'meshes/base/visual.gltf', 'meshes/arm/visual.gltf')
    bundle = urdf_sync.build_bundle(text, Packages(shares={}), str(root))
    assert bundle.left_out == []
    refs = _sent_refs(bundle)
    assert len(refs) == 2 and len(set(refs)) == 2, refs
    for folder, ref in zip(('base', 'arm'), refs):
        assert ref.startswith('xparo_meshes/') and ref.endswith('/visual.gltf'), ref
        assert bundle.files[ref].sha256 == sha((root / 'meshes' / folder / 'visual.gltf').read_bytes())
        buffer = _buffer_of(bundle, ref)
        assert buffer is not None and buffer.sha256 == sha(payloads[folder]) and buffer.size == len(payloads[folder])
        assert buffer.visual
    assert len(bundle.files) == 5                       # 2 glTFs, 2 buffers, the URDF
    # the same files somewhere else on another robot: the same paths, the same set (one model, no ping-pong)
    other = tmp_path / 'other' / 'place'
    shutil.copytree(root, other)
    again = urdf_sync.build_bundle(text, Packages(shares={}), str(other))
    assert again.hash == bundle.hash and sorted(again.files) == sorted(bundle.files)
    # a mesh with no files of its own beside it keeps the flat name
    (root / 'meshes' / 'base' / 'plate.stl').write_bytes(b'solid p\nendsolid p\n')
    flat = urdf_sync.build_bundle(_one_mesh('meshes/base/plate.stl'), Packages(shares={}), str(root))
    assert set(flat.files) == {'urdf/r.urdf', f'xparo_meshes/{sha(b"solid p" + bytes([10]) + b"endsolid p" + bytes([10]))[:8]}_plate.stl'}


def test_gltf_buffers_outside_every_package_in_other_layouts(tmp_path):
    """(Review r3 G1) A buffer in a sub-folder or one folder up keeps its place beside the glTF; two copies of one
    glTF + buffer share one folder; two copies of one mesh in two folders both resolve; a buffer climbing out of
    every folder is left out (the website then reports it missing, never another mesh's bytes)."""
    root = tmp_path / 'robot'
    (root / 'meshes' / 'a' / 'bufs').mkdir(parents=True)
    (root / 'meshes' / 'shared').mkdir(parents=True)
    (root / 'meshes' / 'b').mkdir(parents=True)
    (root / 'meshes' / 'a' / 'bufs' / 'visual.bin').write_bytes(b'\1' * 24)
    (root / 'meshes' / 'a' / 'visual.gltf').write_text(_gltf_doc('bufs/visual.bin', 24, 'a'))
    (root / 'meshes' / 'shared' / 'visual.bin').write_bytes(b'\2' * 48)
    (root / 'meshes' / 'b' / 'visual.gltf').write_text(_gltf_doc('../shared/visual.bin', 48, 'b'))
    bundle = urdf_sync.build_bundle(_two_links('Lay', 'meshes/a/visual.gltf', 'meshes/b/visual.gltf'),
                                    Packages(shares={}), str(root))
    assert bundle.left_out == []
    a, b = _sent_refs(bundle)
    assert _buffer_of(bundle, a, 'bufs/visual.bin').sha256 == sha(b'\1' * 24)
    assert _buffer_of(bundle, b, '../shared/visual.bin').sha256 == sha(b'\2' * 48)
    assert a.split('/')[1] != b.split('/')[1]           # each in a folder of its own
    # two copies of the same glTF + buffer in two folders: one folder, both links resolve to it
    _per_mesh_folders(root, {'c': b'\3' * 12, 'd': b'\3' * 12})
    (root / 'meshes' / 'd' / 'visual.gltf').write_bytes((root / 'meshes' / 'c' / 'visual.gltf').read_bytes())
    same = urdf_sync.build_bundle(_two_links('Same', 'meshes/c/visual.gltf', 'meshes/d/visual.gltf'),
                                  Packages(shares={}), str(root))
    assert same.left_out == [] and len(set(_sent_refs(same))) == 1 and len(same.files) == 3
    # two copies of one STL (the same bytes, the same name) in two folders: both links draw it
    for folder in ('left', 'right'):
        (root / folder).mkdir()
        (root / folder / 'wheel.stl').write_bytes(b'solid w\nendsolid w\n')
    wheels = urdf_sync.build_bundle(_two_links('Wheels', 'left/wheel.stl', 'right/wheel.stl'), Packages(shares={}),
                                    str(root))
    assert wheels.left_out == [] and len(set(_sent_refs(wheels))) == 1 and len(wheels.files) == 2
    # a buffer climbing out of every folder (past the file system's root) is left out with its reason
    (root / 'meshes' / 'e').mkdir()
    (root / 'meshes' / 'e' / 'visual.gltf').write_text(_gltf_doc('../' * 40 + 'x.bin', 12, 'e'))
    climb = urdf_sync.build_bundle(_one_mesh('meshes/e/visual.gltf'), Packages(shares={}), str(root))
    assert len(climb.left_out) == 1 and 'outside the mesh folder' in climb.left_out[0], climb.left_out
    assert [p for p in climb.files if p.endswith('.bin')] == []
