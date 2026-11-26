import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
import cv2
import numpy as np
from vision_robot.server import Application, Handler
from vision_robot.settings import Settings


class HTTP(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        image = np.full((480,640,3),240,np.uint8)
        image[140:280,100:240] = (20,30,200)
        cls.fixture = Path(cls.temp.name)/"fixture.jpg"
        cv2.imwrite(str(cls.fixture),image)
        settings=Settings(Path(cls.temp.name)/"state")
        settings.update(lambda data:data["detector"].update(backend="color"))
        cls.app = Application(settings,image=cls.fixture)
        cls.app.start()
        cls.server = ThreadingHTTPServer(("127.0.0.1",0),Handler)
        cls.server.application = cls.app
        cls.server.daemon_threads = True
        cls.thread = threading.Thread(target=cls.server.serve_forever,daemon=True)
        cls.thread.start()
        cls.url = "http://127.0.0.1:%d" % cls.server.server_address[1]
        deadline = time.monotonic()+5
        while time.monotonic()<deadline and not cls.app.state()["camera_ready"]:
            time.sleep(.03)
        if not cls.app.state()["camera_ready"]:
            raise RuntimeError("fixture analysis failed: "+cls.app.error)

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown();cls.server.server_close();cls.app.close()
        cls.temp.cleanup()

    def get(self,path):
        with urlopen(self.url+path,timeout=3) as response:
            return response.read(),response.headers

    def post(self,path,body,token=True):
        headers={"Content-Type":"application/json"}
        if token:headers["X-Car-Token"]=self.app.token
        request=Request(self.url+path,data=json.dumps(body).encode(),headers=headers,method="POST")
        with urlopen(request,timeout=3) as response:
            return json.load(response)

    def test_replay_is_not_mislabeled_as_live_or_hardware(self):
        state=json.loads(self.get("/api/state")[0])
        self.assertEqual(state["source"],"IMAGE_REPLAY")
        self.assertFalse(state["hardware_motion_enabled"])
        self.assertTrue(state["camera_ready"])

    def test_mutation_requires_page_token(self):
        with self.assertRaises(HTTPError) as caught:
            self.post("/api/simulation/start",{"code":"156+123+516+231"},token=False)
        self.assertEqual(caught.exception.code,403)

    def test_camera_jpeg_and_print_target_are_real_resources(self):
        image,headers=self.get("/api/frame.jpg")
        decoded=cv2.imdecode(np.frombuffer(image,np.uint8),cv2.IMREAD_COLOR)
        self.assertEqual(decoded.shape[:2],(480,640))
        self.assertEqual(headers["Content-Type"],"image/jpeg")
        self.assertIn(b'width="210mm"',self.get("/calibration-target.svg")[0])
        pdf,pdf_headers=self.get("/calibration-target.pdf")
        self.assertTrue(pdf.startswith(b"%PDF-"))
        self.assertEqual(pdf_headers["Content-Type"],"application/pdf")

    def test_page_is_complete_and_has_no_template_token(self):
        html=self.get("/")[0].decode()
        self.assertNotIn("@@TOKEN@@",html)
        self.assertIn(self.app.token,html)
        for element in ["sampleColor","captureBoard","fitPlane","validatePlane","startSimulation","injectFault"]:
            self.assertIn('id="'+element+'"',html)

    def test_live_sampling_saves_only_requested_color(self):
        self.post("/api/colors/sample",{"color":1,"roi":[130,170,50,50]})
        state=json.loads(self.get("/api/state")[0])
        self.assertTrue(state["settings"]["colors"]["1"]["learned"])
        self.assertFalse(state["settings"]["colors"]["2"]["learned"])

    def test_plane_fit_and_independent_validation_through_api(self):
        src=[[100,50],[500,50],[500,250],[100,250]]
        dst=[[0,0],[200,0],[200,100],[0,100]]
        result=self.post("/api/calibration/plane/fit",{"plane":"process","pixels":src,"millimeters":dst})["result"]
        self.assertFalse(result["validated"])
        result=self.post("/api/calibration/plane/validate",{"plane":"process",
                    "pixels":[[200,100],[400,100],[300,200]],
                    "millimeters":[[50,25],[150,25],[100,75]]})["result"]
        self.assertTrue(result["passed"])
        state=json.loads(self.get("/api/state")[0])
        self.assertTrue(state["settings"]["planes"]["process"]["validated"])
        self.assertIsNone(state["settings"]["intrinsics"])

    def test_invalid_task_is_rejected_before_start(self):
        with self.assertRaises(HTTPError) as caught:
            self.post("/api/simulation/start",{"code":"156+111+516+231"})
        self.assertEqual(caught.exception.code,400)

    def test_real_chessboard_is_required(self):
        with self.assertRaises(HTTPError) as caught:
            self.post("/api/calibration/intrinsics/capture",{"cols":9,"rows":6,"square_mm":20})
        self.assertEqual(caught.exception.code,400)


if __name__=="__main__":
    unittest.main()
