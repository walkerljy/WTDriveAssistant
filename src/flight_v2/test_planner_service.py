import sys
import threading
import unittest
from http.server import ThreadingHTTPServer
from types import SimpleNamespace

import requests

from .planner_server import Handler, ServiceControl, replacement_command


class PlannerServiceTests(unittest.TestCase):
    def serve(self):
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        server.planner=SimpleNamespace()
        control=ServiceControl(server,delay=.01)
        server.control=control
        thread=threading.Thread(target=server.serve_forever,daemon=True)
        thread.start()
        return server,control,thread,f'http://127.0.0.1:{server.server_port}/api/'

    def test_restart_replies_then_stops_server(self):
        server,control,thread,api=self.serve()
        try:
            with requests.Session() as s:
                s.trust_env=False
                r=s.post(api+'restart',json={},timeout=3)
            self.assertEqual(r.status_code,200)
            self.assertEqual(r.json(),{'ok':True,'action':'restart'})
            thread.join(3)
            self.assertFalse(thread.is_alive())
            self.assertEqual(control.action,'restart')
        finally:
            server.server_close()

    def test_shutdown_replies_then_stops_server(self):
        server,control,thread,api=self.serve()
        try:
            with requests.Session() as s:
                s.trust_env=False
                r=s.post(api+'shutdown',json={},timeout=3)
            self.assertEqual(r.status_code,200)
            self.assertEqual(r.json(),{'ok':True,'action':'shutdown'})
            thread.join(3)
            self.assertFalse(thread.is_alive())
            self.assertEqual(control.action,'shutdown')
        finally:
            server.server_close()

    def test_control_requests_are_local_and_single_use(self):
        server,control,thread,api=self.serve()
        try:
            with requests.Session() as s:
                s.trust_env=False
                r=s.post(api+'shutdown',json={},headers={'Origin':'https://example.org'},timeout=3)
                self.assertEqual(r.status_code,403)
                self.assertIsNone(control.action)
                self.assertTrue(thread.is_alive())
                self.assertTrue(control.claim('shutdown'))
                r=s.post(api+'restart',json={},timeout=3)
                self.assertEqual(r.status_code,409)
                self.assertIn('error',r.json())
                self.assertTrue(thread.is_alive())
                control.trigger()
            thread.join(3)
            self.assertFalse(thread.is_alive())
        finally:
            server.server_close()

    def test_replacement_keeps_startup_options_without_reopening_browser(self):
        cmd=replacement_command(18888,level='air_ladoga',offline=True)
        self.assertEqual(cmd[0],sys.executable)
        self.assertIn('-m',cmd)
        self.assertEqual(cmd[cmd.index('-m')+1],'src.flight_v2.planner_server')
        self.assertEqual(cmd[cmd.index('--port')+1],'18888')
        self.assertEqual(cmd[cmd.index('--level')+1],'air_ladoga')
        self.assertIn('--offline',cmd)
        self.assertNotIn('--open',cmd)
        plain=replacement_command(8765)
        self.assertNotIn('--level',plain)
        self.assertNotIn('--offline',plain)


if __name__=='__main__':
    unittest.main()
