"""Versioned reference maps, not live controller/checkpoint serialization."""
from dataclasses import dataclass, asdict
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

from change_detection import Config, Detection


def text_id(value):
    return isinstance(value, str) and bool(value.strip())


def object_number(value):
    if not isinstance(value, str) or not re.fullmatch(r'obj-[0-9]{4,}', value):
        raise ValueError('invalid persistent object ID')
    number = int(value[4:])
    if number < 1 or value != f'obj-{number:04d}':
        raise ValueError('object ID is not canonical')
    return number


@dataclass(frozen=True)
class ReferenceObject:
    object_id: str
    detection: Detection
    present: bool

    def __post_init__(self):
        object_number(self.object_id)
        if not isinstance(self.detection, Detection) or type(self.present) is not bool:
            raise ValueError('invalid reference object')


@dataclass(frozen=True)
class ReferenceMap:
    map_id: str
    source_session_id: str
    frame_id: str
    captured_timestamp_ns: int
    next_object_id: int
    config: Config
    objects: tuple

    def __post_init__(self):
        if not all(text_id(v) for v in (self.map_id, self.source_session_id, self.frame_id)):
            raise ValueError('map, session and frame IDs must be nonempty')
        if type(self.captured_timestamp_ns) is not int or self.captured_timestamp_ns < 0:
            raise ValueError('reference timestamp must be a nonnegative integer')
        if not isinstance(self.config, Config) or any(not isinstance(o, ReferenceObject) for o in self.objects):
            raise ValueError('invalid reference configuration or objects')
        numbers = [object_number(o.object_id) for o in self.objects]
        if len(set(numbers)) != len(numbers):
            raise ValueError('duplicate persistent object IDs')
        if type(self.next_object_id) is not int or self.next_object_id <= max(numbers, default=0):
            raise ValueError('next object ID would reuse an existing ID')
        object.__setattr__(self, 'objects', tuple(self.objects))

    def to_dict(self):
        return {'schema_version': 1, 'map_id': self.map_id, 'source_session_id': self.source_session_id,
                'frame_id': self.frame_id, 'captured_timestamp_ns': self.captured_timestamp_ns,
                'next_object_id': self.next_object_id, 'config': asdict(self.config),
                'objects': [{'object_id': o.object_id, 'present': o.present,
                             'detection': asdict(o.detection)} for o in self.objects]}

    @classmethod
    def from_dict(cls, data):
        required = {'schema_version', 'map_id', 'source_session_id', 'frame_id',
                    'captured_timestamp_ns', 'next_object_id', 'config', 'objects'}
        if set(data) != required or type(data['schema_version']) is not int or data['schema_version'] != 1:
            raise ValueError('unsupported reference schema or fields')
        if not isinstance(data['objects'], list):
            raise ValueError('reference objects must be a list')
        if not isinstance(data['config'], dict) or set(data['config']) != set(asdict(Config())):
            raise ValueError('reference must contain the complete versioned configuration')
        objects = []
        for item in data['objects']:
            if set(item) != {'object_id', 'present', 'detection'}:
                raise ValueError('unexpected reference object fields')
            if set(item['detection']) != {'category', 'position', 'evidence', 'confidence', 'model_version'}:
                raise ValueError('reference detection metadata must be complete')
            objects.append(ReferenceObject(item['object_id'], Detection(**item['detection']), item['present']))
        return cls(data['map_id'], data['source_session_id'], data['frame_id'],
                   data['captured_timestamp_ns'], data['next_object_id'], Config(**data['config']), tuple(objects))


def canonical_bytes(payload):
    return json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(',', ':'),
                      allow_nan=False).encode('utf-8')


def save_reference(reference, path):
    if not isinstance(reference, ReferenceMap):
        raise ValueError('expected validated ReferenceMap')
    payload = reference.to_dict()
    envelope = {'sha256': hashlib.sha256(canonical_bytes(payload)).hexdigest(), 'payload': payload}
    encoded = json.dumps(envelope, ensure_ascii=False, indent=2, allow_nan=False).encode('utf-8')
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.reference-', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        # Publish only the fully written file, with exclusive creation. No
        # overwrite race; a filesystem lacking hardlinks reports an error.
        os.link(temporary, path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def load_reference(path, max_bytes=16*1024*1024):
    if type(max_bytes) is not int or max_bytes <= 0:
        raise ValueError('max_bytes must be a positive integer')
    with Path(path).open('rb') as stream:
        encoded = stream.read(max_bytes+1)
    if len(encoded) > max_bytes:
        raise ValueError('reference file exceeds size limit')
    def unique_pairs(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError('duplicate JSON key in reference')
            result[key] = value
        return result
    data = json.loads(encoded, object_pairs_hook=unique_pairs)
    if set(data) != {'payload', 'sha256'} or not isinstance(data['sha256'], str):
        raise ValueError('invalid reference envelope')
    digest = hashlib.sha256(canonical_bytes(data['payload'])).hexdigest()
    if digest != data['sha256']:
        raise ValueError('reference checksum mismatch')
    return ReferenceMap.from_dict(data['payload'])
