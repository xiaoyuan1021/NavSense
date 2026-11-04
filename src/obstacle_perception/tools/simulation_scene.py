"""Change actual Gazebo demo geometry; never generate perception observations.

Only the three reserved navsense_demo_* entities below may be deleted. All
requests are asynchronous; a late response keeps scene ownership until known.
"""
import time
import xml.etree.ElementTree as ET


NAMES = ('navsense_demo_target', 'navsense_demo_added', 'navsense_demo_occluder')
TARGET = (NAMES[0], (-0.6, -1.5), (0.35, 0.35, 0.5), '0.8 0.2 0.1 1')
SCENARIOS = {
    'baseline': (TARGET,),
    'moved': ((NAMES[0], (-0.2, -1.5), TARGET[2], TARGET[3]),),
    'added': (TARGET, (NAMES[1], (0.2, -1.95), (0.3, 0.3, 0.45), '0.1 0.5 0.8 1')),
    'occluded': (TARGET, (NAMES[2], (-1.2, -1.5), (0.2, 0.65, 0.65), '0.5 0.5 0.5 1')),
    'removed': (),
}


def model_xml(name, dimensions, color):
    if name not in NAMES:
        raise ValueError('entity is not owned by the NavSense demo')
    sdf = ET.Element('sdf', version='1.6')
    model = ET.SubElement(sdf, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='body')
    for tag in ('collision', 'visual'):
        item = ET.SubElement(link, tag, name=tag)
        box = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = ' '.join(map(str, dimensions))
        if tag == 'visual':
            material = ET.SubElement(item, 'material')
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color
    return ET.tostring(sdf, encoding='unicode')


class SimulationScene:
    def __init__(self, node, *, timeout_s=15.0):
        from gazebo_msgs.srv import DeleteEntity, SpawnEntity
        self.node, self.timeout_s = node, timeout_s
        self.types = {'delete': DeleteEntity, 'spawn': SpawnEntity}
        self.clients = {kind: node.create_client(cls, '/' + kind + '_entity')
                        for kind, cls in self.types.items()}
        self.operations, self.future = [], None
        self.scenario, self.status, self.error = '', '未应用演示场景', ''
        self.requested, self.started = '', 0.0

    def report(self):
        return {'busy': bool(self.operations or self.future), 'scenario': self.scenario,
                'status': self.status, 'error': self.error}

    def apply(self, scenario):
        if scenario not in SCENARIOS:
            raise ValueError('unknown demo scenario')
        if self.report()['busy']:
            return False
        self.operations = [('delete', name) for name in NAMES]
        self.operations += [('spawn', item) for item in SCENARIOS[scenario]]
        self.requested, self.error, self.status = scenario, '', '正在更新仿真场景'
        self.started = time.monotonic()
        return True

    def _fail(self, message):
        self.error, self.status = message, '场景更新失败：' + message
        self.operations.clear()
        self.future = None
        # A failed transaction can leave partial geometry, so no scenario claim.
        self.scenario = ''

    def poll(self):
        if not self.operations:
            return
        kind, value = self.operations[0]
        now = time.monotonic()
        if self.future is not None:
            if not self.future.done():
                if now-self.started > self.timeout_s:
                    self.status = '等待场景操作确认，暂不可开始任务'
                return
            try:
                response = self.future.result()
                absent = kind == 'delete' and 'not exist' in response.status_message.lower()
                if not response.success and not absent:
                    self._fail(response.status_message)
                    return
            except Exception as exc:
                self._fail(str(exc))
                return
            self.future = None
            self.operations.pop(0)
            self.started = now
            if not self.operations:
                self.scenario, self.status = self.requested, '场景已就绪'
            return
        client = self.clients[kind]
        if not client.service_is_ready():
            if now-self.started > self.timeout_s:
                self._fail('未连接 Gazebo 场景服务')
            return
        request = self.types[kind].Request()
        if kind == 'delete':
            request.name = value
        else:
            name, position, dimensions, color = value
            request.name, request.xml, request.reference_frame = name, model_xml(name, dimensions, color), 'world'
            request.initial_pose.position.x, request.initial_pose.position.y = position
            request.initial_pose.position.z = dimensions[2]/2
            request.initial_pose.orientation.w = 1.0
        try:
            self.future = client.call_async(request)
            self.started = now
        except Exception as exc:
            self._fail(str(exc))

    def close(self):
        self.operations.clear()
        for client in self.clients.values():
            self.node.destroy_client(client)
