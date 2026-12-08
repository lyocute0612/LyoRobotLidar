"""Reconnect timing and clock-reference configuration must stay bounded."""
import unittest
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from lyo_robot.connection import ConnectionRetry
from lyo_robot.time_sync import client_config, server_config


class ConnectionTests(unittest.TestCase):
    def test_late_board_retries_and_explicit_stop_pauses(self):
        retry = ConnectionRetry()
        self.assertTrue(retry.due(0))
        self.assertFalse(retry.due(1))
        self.assertTrue(retry.due(5))
        retry.pause()
        self.assertFalse(retry.due(100))
        retry.request()
        self.assertTrue(retry.due(101))
        self.assertFalse(retry.due(110, busy=True))

    def test_clock_config_does_not_open_public_ntp_or_fall_back_to_another_clock(self):
        server = server_config('/run/user/1000/lyo-clock')
        self.assertIn('local stratum 10', server)
        self.assertNotIn('\nserver ', server)
        self.assertNotIn('allow 0.0.0.0', server)
        client = client_config('my-laptop.local')
        self.assertIn('server my-laptop.local port 1123', client)
        self.assertIn('10.42.51.1', client)
        self.assertNotIn('pool ', client)
        for host in ('a\nallow all', '-f', 'a b'):
            with self.assertRaises(ValueError):
                client_config(host)
        for network in ('0.0.0.0/0', '8.8.8.0/24'):
            with self.assertRaises(ValueError):
                server_config('/run/user/1000/lyo-clock', (network,))

    def test_network_renewal_leaves_healthy_sensors_running_and_recovers_stopped_ones(self):
        path = Path(__file__).resolve().parents[1] / 'deploy/pi5/lyo-network-ready.py'
        spec = importlib.util.spec_from_file_location('network_ready', path)
        helper = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(helper)
        active = [True]
        stopped = set()
        calls = []
        def run(args, **kwargs):
            calls.append(args)
            if args[0] == 'ip':
                data = [{'ifname': 'wlan0', 'addr_info': [dict(family='inet', scope='global',local='10.42.51.2')]}] if active[0] else []
                return SimpleNamespace(stdout=json.dumps(data), returncode=0)
            if args[:2] == ['docker', 'inspect']:
                return SimpleNamespace(stdout='[]|' + ('false' if args[-1] in stopped else 'true'), returncode=0)
            return SimpleNamespace(stdout='', returncode=0)
        with TemporaryDirectory() as directory:
            root = Path(directory)
            checkpoint, maintenance = root/'state.json', root/'maintenance'
            helper.update(checkpoint,run,maintenance)
            self.assertEqual(sum(c[:2]==['docker','restart'] for c in calls),3)
            calls.clear();helper.update(checkpoint,run,maintenance)
            self.assertFalse(any(c[0]=='docker' and c[1] in ('start','restart') for c in calls))
            stopped.add('microros-pi');calls.clear();helper.update(checkpoint,run,maintenance)
            self.assertIn(['docker','start','microros-pi'],calls)
            maintenance.touch();calls.clear();helper.update(checkpoint,run,maintenance)
            self.assertEqual(calls,[])
            maintenance.unlink();active[0]=False;calls.clear();helper.update(checkpoint,run,maintenance)
            self.assertEqual(json.loads(checkpoint.read_text()),[])
            self.assertFalse(any(c[:2]==['docker','restart'] for c in calls))
