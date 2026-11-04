"""Gazebo scene transaction tests using pending/completed RPC futures, no ROS."""
from concurrent.futures import Future
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from simulation_scene import NAMES, SCENARIOS, SimulationScene, model_xml


class DeleteRequest:
    def __init__(self):
        self.name = ''


class SpawnRequest:
    def __init__(self):
        self.name = self.xml = self.reference_frame = ''
        self.initial_pose = NS(position=NS(x=0.0, y=0.0, z=0.0),
                               orientation=NS(x=0.0, y=0.0, z=0.0, w=0.0))


class Client:
    def __init__(self):
        self.ready = True
        self.requests = []
        self.futures = []
        self.send_error = None

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        if self.send_error is not None:
            raise self.send_error
        self.requests.append(request)
        future = Future()
        self.futures.append(future)
        return future


class Node:
    def __init__(self):
        self.clients, self.destroyed = {}, []

    def create_client(self, kind, name):
        self.clients[name] = Client()
        return self.clients[name]

    def destroy_client(self, client):
        self.destroyed.append(client)


class SceneRpcTests(unittest.TestCase):
    def setUp(self):
        services = ModuleType('gazebo_msgs.srv')
        services.DeleteEntity = NS(Request=DeleteRequest)
        services.SpawnEntity = NS(Request=SpawnRequest)
        self.modules = patch.dict(sys.modules, {'gazebo_msgs': ModuleType('gazebo_msgs'),
                                               'gazebo_msgs.srv': services})
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.wall = 1.0
        self.clock = patch('simulation_scene.time.monotonic', side_effect=lambda: self.wall)
        self.clock.start()
        self.addCleanup(self.clock.stop)
        self.node = Node()
        self.scene = SimulationScene(self.node)

    def finish_operation(self, success=True, status='done'):
        if self.scene.future is None:
            self.scene.poll()
        self.assertIsNotNone(self.scene.future)
        self.scene.future.set_result(NS(success=success, status_message=status))
        self.scene.poll()

    def finish_scene(self):
        while self.scene.report()['busy']:
            self.finish_operation()

    def test_ready_requires_all_delete_and_spawn_responses(self):
        self.assertTrue(self.scene.apply('baseline'))
        self.assertEqual(self.scene.report()['scenario'], '')
        for index in range(3):
            self.finish_operation()
            self.assertTrue(self.scene.report()['busy'])
            self.assertEqual(self.scene.report()['scenario'], '')
            self.assertEqual(self.node.clients['/delete_entity'].requests[index].name, NAMES[index])
        self.scene.poll()  # Spawn submitted, but no server response yet.
        request = self.node.clients['/spawn_entity'].requests[0]
        self.assertTrue(self.scene.report()['busy'])
        self.assertEqual(request.name, NAMES[0])
        self.assertEqual(request.reference_frame, 'world')
        self.assertEqual(request.initial_pose.position.z, SCENARIOS['baseline'][0][2][2] / 2)
        self.assertEqual(request.initial_pose.orientation.w, 1.0)
        sdf = ET.fromstring(request.xml)
        self.assertEqual(sdf.find('model').get('name'), NAMES[0])
        self.assertEqual(sdf.find('model/static').text, 'true')
        self.finish_operation()
        self.assertFalse(self.scene.report()['busy'])
        self.assertEqual(self.scene.report()['scenario'], 'baseline')
        self.assertEqual(self.scene.report()['error'], '')

    def test_missing_entities_are_idempotent_delete_success(self):
        self.scene.apply('removed')
        for name in NAMES:
            self.finish_operation(False, f'Entity [{name}] does not exist in the world')
        self.assertEqual(self.scene.report()['scenario'], 'removed')
        self.assertFalse(self.node.clients['/spawn_entity'].requests)

    def test_pending_rpc_retains_ownership_after_timeout_until_late_response(self):
        self.scene.apply('baseline')
        self.scene.poll()
        old_future = self.scene.future
        self.wall += 60.0
        self.scene.poll()
        self.assertTrue(self.scene.report()['busy'])
        self.assertIs(self.scene.future, old_future)
        self.assertFalse(self.scene.apply('removed'))
        self.assertEqual(len(self.node.clients['/delete_entity'].requests), 1)
        self.assertIn('确认', self.scene.report()['status'])
        self.finish_operation()
        self.assertTrue(self.scene.report()['busy'])
        self.finish_scene()
        self.assertEqual(self.scene.report()['scenario'], 'baseline')

    def test_service_not_discovered_times_out_without_sending_or_claiming_scene(self):
        self.node.clients['/delete_entity'].ready = False
        self.scene.apply('baseline')
        self.scene.poll()
        self.assertTrue(self.scene.report()['busy'])
        self.wall += 16
        self.scene.poll()
        self.assertFalse(self.scene.report()['busy'])
        self.assertTrue(self.scene.report()['error'])
        self.assertEqual(self.scene.report()['scenario'], '')
        self.assertFalse(self.node.clients['/delete_entity'].requests)

    def test_partial_transaction_failure_clears_previous_scenario_claim(self):
        self.scene.apply('baseline')
        self.finish_scene()
        self.assertEqual(self.scene.report()['scenario'], 'baseline')
        self.scene.apply('added')
        self.finish_operation()  # Real geometry may already have been deleted.
        self.finish_operation(False, 'Gazebo refused deletion')
        self.assertFalse(self.scene.report()['busy'])
        self.assertEqual(self.scene.report()['scenario'], '')
        self.assertIn('refused', self.scene.report()['error'])
        self.assertEqual(len(self.node.clients['/spawn_entity'].requests), 1)

    def test_spawn_not_exist_failure_is_not_mistaken_for_idempotent_delete(self):
        self.scene.apply('baseline')
        for _ in NAMES:
            self.finish_operation()
        self.finish_operation(False, 'Resource does not exist')
        self.assertFalse(self.scene.report()['busy'])
        self.assertEqual(self.scene.report()['scenario'], '')
        self.assertIn('Resource', self.scene.report()['error'])

    def test_send_and_response_exceptions_never_claim_scene_success(self):
        self.node.clients['/delete_entity'].send_error = RuntimeError('send failed')
        self.scene.apply('baseline')
        self.scene.poll()
        self.assertFalse(self.scene.report()['busy'])
        self.assertIn('send failed', self.scene.report()['error'])
        self.node.clients['/delete_entity'].send_error = None
        self.assertTrue(self.scene.apply('baseline'))
        self.scene.poll()
        self.scene.future.set_exception(RuntimeError('response transport failed'))
        self.scene.poll()
        self.assertFalse(self.scene.report()['busy'])
        self.assertEqual(self.scene.report()['scenario'], '')
        self.assertIn('transport', self.scene.report()['error'])

    def test_all_scenarios_only_address_reserved_entities(self):
        for scenario, expected in SCENARIOS.items():
            with self.subTest(scenario=scenario):
                self.node = Node()
                self.scene = SimulationScene(self.node)
                self.scene.apply(scenario)
                self.finish_scene()
                deleted = [request.name for request in self.node.clients['/delete_entity'].requests]
                spawned = [request.name for request in self.node.clients['/spawn_entity'].requests]
                self.assertEqual(deleted, list(NAMES))
                self.assertEqual(spawned, [item[0] for item in expected])
                self.assertEqual(self.scene.report()['scenario'], scenario)

    def test_unknown_scenario_and_unowned_model_are_rejected(self):
        with self.assertRaises(ValueError):
            self.scene.apply('delete_robot')
        with self.assertRaises(ValueError):
            model_xml('turtlebot3', (1, 1, 1), '1 1 1 1')
        self.assertFalse(self.scene.report()['busy'])

    def test_close_after_completed_transaction_releases_clients(self):
        self.scene.apply('removed')
        self.finish_scene()
        self.scene.close()
        self.assertEqual(set(self.node.destroyed), set(self.node.clients.values()))


if __name__ == '__main__':
    unittest.main()
