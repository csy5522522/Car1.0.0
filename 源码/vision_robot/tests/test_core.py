from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
import cv2
import numpy as np

from vision_robot.settings import DEFAULTS, Settings
from vision_robot.geometry import fit_plane, project_point, validate_plane, IntrinsicCalibration, calibration_target_svg
from vision_robot.task import TaskCode, TaskLatch, Simulation
from vision_robot.vision import learn_color, color_labels, Tracker, VisionEngine, encode_digit, read_digit
from vision_robot.control import Alignment, Observation, ActionVerifier, ActionFeedback
from copy import deepcopy


class Tasks(unittest.TestCase):
    def test_second_storage_uses_color_mapping_not_second_process_slots(self):
        ops = TaskCode.parse("156+123+516+231").operations()
        second_process = [o["slot"] for o in ops if o["kind"]=="place" and o["station"]=="process" and o["batch"]==2]
        second_storage = [o["slot"] for o in ops if o["kind"]=="place" and o["station"]=="storage" and o["batch"]==2]
        self.assertEqual(second_process, [2,3,1])
        self.assertEqual(second_storage, [2,1,3])
        self.assertTrue(all(o["level"]==1 for o in ops if o["kind"]=="place" and o["station"]=="storage" and o["batch"]==2))

    def test_rejects_semantically_invalid_tasks(self):
        for value in ["111+123+111+123", "156+113+516+231", "156+123+123+231",
                      "156+123+516", "156+123+516+234", "<script>156+123+516+231"]:
            with self.subTest(value=value), self.assertRaises(ValueError):
                TaskCode.parse(value)

    def test_qr_requires_two_consistent_recent_decodes(self):
        latch = TaskLatch()
        self.assertIsNone(latch.feed("156+123+516+231", 1))
        self.assertIsNone(latch.feed("156+123+516+231", 3))
        self.assertIsNotNone(latch.feed("156+123+516+231", 3.1))
        self.assertIsNone(latch.feed("bad", 3.2))
        self.assertIsNone(latch.feed("156+123+516+231", 3.3))

    def run_sim(self, fault=None):
        sim = Simulation()
        sim.start("156+123+516+231")
        for i in range(4000):
            if fault and sim.phase=="ALIGN":
                sim.inject(fault)
                fault = None
            sim.tick(i*.05)
            if sim.state != "running":
                return sim
        self.fail("simulation did not terminate")

    def test_complete_two_batches_and_verified_inventory(self):
        sim = self.run_sim()
        self.assertEqual(sim.state, "complete")
        self.assertEqual((sim.picks,sim.places), (12,12))
        self.assertEqual(sim.cargo, {})
        self.assertEqual(sim.process, {})
        self.assertEqual(sim.storage, {1:[1,1],2:[5,5],3:[6,6]})

    def test_lost_target_stops_without_inventory_changes(self):
        sim = self.run_sim("lost_target")
        self.assertEqual(sim.state,"fault")
        self.assertEqual((sim.picks,sim.places),(0,0))
        self.assertFalse(sim.cargo)
        sim.tick(1000)
        self.assertEqual(sim.state,"fault")

    def test_grip_failure_does_not_increment_success(self):
        sim = self.run_sim("grip_failure")
        self.assertEqual(sim.state,"fault")
        self.assertEqual(sim.picks,0)
        self.assertFalse(sim.cargo)

    def test_place_failure_does_not_reposition_or_count(self):
        sim = self.run_sim("place_failure")
        self.assertEqual(sim.state,"fault")
        self.assertEqual(sim.places,0)
        self.assertEqual(len(sim.cargo),3)
        index = sim.index
        sim.tick(100)
        self.assertEqual(sim.index,index)

    def test_clock_gap_fails_closed(self):
        sim = Simulation();sim.start("156+123+516+231");sim.tick(1);sim.tick(4)
        self.assertEqual(sim.state,"fault")

    def test_station_observation_headings_are_distinct(self):
        ops = TaskCode.parse("156+123+516+231").operations()
        self.assertEqual({o["station"]:o["observation_heading"] for o in ops if o["kind"]=="navigate" and o["station"]!="start"},
                         {"qr":"east","raw":"north","process":"south","storage":"west"})


class Geometry(unittest.TestCase):
    def setUp(self):
        self.src = [[100,100],[500,100],[500,400],[100,400]]
        self.dst = [[0,0],[200,0],[200,150],[0,150]]
        self.model = fit_plane(self.src,self.dst,(640,480),"K1")

    def test_known_metric_projection(self):
        point, note = project_point(self.model,[300,250],(640,480),"K1")
        np.testing.assert_allclose(point,[100,75],atol=1e-6)
        self.assertIn("预览",note)

    def test_outside_and_wrong_intrinsic_rejected(self):
        self.assertIsNone(project_point(self.model,[50,50],(640,480),"K1")[0])
        self.assertIsNone(project_point(self.model,[300,250],(640,480),"K2")[0])
        self.assertIsNone(project_point(self.model,[300,250],(1280,720),"K1")[0])

    def test_independent_validation_detects_bad_scale(self):
        points=[[200,175],[400,175],[300,325]]
        valid=validate_plane(self.model,points,[[50,37.5],[150,37.5],[100,112.5]])
        self.assertTrue(valid["passed"])
        bad=validate_plane(self.model,points,[[55,37.5],[155,37.5],[105,112.5]])
        self.assertFalse(bad["passed"])
        self.assertAlmostEqual(bad["max_error_mm"],5,places=4)

    def test_cannot_validate_using_fitting_points(self):
        with self.assertRaises(ValueError):
            validate_plane(self.model,self.src[:3],self.dst[:3])

    def test_rejects_crossed_or_collinear_points(self):
        with self.assertRaises(ValueError):
            fit_plane([self.src[i] for i in [0,2,1,3]],self.dst,(640,480))
        with self.assertRaises(ValueError):
            fit_plane([[1,1],[2,2],[3,3],[4,4]],self.dst,(640,480))

    def test_recover_intrinsics_from_known_projected_board(self):
        c=IntrinsicCalibration();c.image_size=(640,480);c.board=(9,6,20.)
        obj=np.zeros((54,3),np.float32);obj[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*20
        k=np.array([[600.,0,320],[0,610,240],[0,0,1.]])
        rng=np.random.default_rng(4)
        for i in range(16):
            rv=rng.uniform(-.35,.35,3);tv=np.array([-80.+rng.uniform(-30,30),-50.+rng.uniform(-20,20),430.+rng.uniform(-50,50)])
            points,_=cv2.projectPoints(obj,rv,tv,k,np.zeros(5))
            c.samples.append(points.astype(np.float32))
        solved=c.solve()
        np.testing.assert_allclose(np.asarray(solved["k"]),k,atol=.05)
        self.assertLess(solved["rms_px"],.01)

    def test_chessboard_duplicate_sample_rejected(self):
        image=np.full((480,640,3),255,np.uint8)
        for y in range(7):
            for x in range(10):
                if (x+y)%2==0:
                    image[100+y*30:130+y*30,100+x*30:130+x*30]=0
        c=IntrinsicCalibration()
        self.assertEqual(c.capture(image,{"cols":9,"rows":6,"square_mm":20}),1)
        with self.assertRaises(ValueError):
            c.capture(image,{"cols":9,"rows":6,"square_mm":20})

    def test_print_target_has_physical_dimensions(self):
        svg=calibration_target_svg()
        self.assertIn('width="210mm"',svg)
        self.assertIn('height="297mm"',svg)
        self.assertIn('Check: 100 mm',svg)


class Vision(unittest.TestCase):
    @staticmethod
    def palette():
        image=np.full((300,640,3),245,np.uint8)
        hsv=[(1,210,210),(27,210,210),(116,220,190),(64,210,190),(0,0,35),(96,115,220)]
        rois=[]
        for i,value in enumerate(hsv):
            bgr=cv2.cvtColor(np.array([[value]],np.uint8),cv2.COLOR_HSV2BGR)[0,0]
            x=15+i*103;image[110:180,x:x+80]=bgr;rois.append([x+15,125,45,40])
        return image,rois

    def test_all_six_realistic_color_samples_stay_distinct(self):
        image,rois=self.palette();settings=deepcopy(DEFAULTS)
        for color,roi in enumerate(rois,1):
            settings["colors"][str(color)]=learn_color(image,roi,color)
        labels,cost=color_labels(image,settings["colors"])
        for color,roi in enumerate(rois,1):
            x,y,w,h=roi
            self.assertTrue(np.all(labels[y:y+h,x:x+w]==color),str(color))
        settings["detector"]["backend"]="color"
        _,obs=VisionEngine().analyze(image,settings,1.,False)
        self.assertEqual({d["color"] for d in obs["detections"]},set(range(1,7)))

    def test_red_sample_wraps_hue_zero(self):
        hsv=np.zeros((30,50,3),np.uint8);hsv[:]=[179,220,220];hsv[:,25:,0]=1
        image=cv2.cvtColor(hsv,cv2.COLOR_HSV2BGR)
        p=learn_color(image,[1,1,48,28],1)
        self.assertEqual(len(p["h"]),2)

    def test_highly_saturated_color_can_be_sampled(self):
        image=np.zeros((50,50,3),np.uint8);image[:]=(0,0,255)
        self.assertTrue(learn_color(image,[5,5,30,30],1)["learned"])

    def test_wrong_roi_is_rejected(self):
        image,_=self.palette()
        with self.assertRaises(ValueError):
            learn_color(image,[-10,0,20,20],1)

    def test_stability_requires_multiple_frames_and_resets_after_loss(self):
        tracker=Tracker()
        def det(x):return {"color":1,"area":500,"center_px":[x,100]}
        for i in range(4):
            ds=[det(100+i*.1)];tracker.update(ds,1+i*.03)
        self.assertTrue(ds[0]["stable"]);old=ds[0]["track_id"]
        ds=[det(120)];tracker.update(ds,1.15)
        self.assertFalse(ds[0]["stable"])
        tracker.update([],2)
        ds=[det(120)];tracker.update(ds,2.1)
        self.assertNotEqual(ds[0]["track_id"],old)
        self.assertFalse(ds[0]["stable"])

    def test_concentric_ring_center_and_unknown_number(self):
        image=np.full((480,640,3),255,np.uint8)
        for radius in [30,37,46,57,70]:
            cv2.circle(image,(320,240),radius,(0,0,0),2)
        rings=VisionEngine.find_rings(image,deepcopy(DEFAULTS))
        self.assertTrue(rings)
        np.testing.assert_allclose(rings[0]["center_px"],[320,240],atol=1)
        self.assertIsNone(rings[0]["slot"])

    def test_station_crop_rejects_hollow_black_ring_as_material(self):
        image = np.full((240, 320, 3), 247, np.uint8)
        cv2.circle(image, (200, 120), 30, (25, 25, 25), 4)
        cv2.circle(image, (70, 120), 15, (25, 25, 25), -1)
        settings = deepcopy(DEFAULTS)
        settings["detector"]["backend"] = "color"
        settings["vision"]["min_solid_fraction"] = .55
        settings["colors"]["5"] = learn_color(image, [65, 115, 10, 10], 5)
        _, state = VisionEngine().analyze(image, settings, 1., False, check_rings=False,
                                          color_regions=((48, 98, 45, 45), (164, 84, 73, 73)))
        self.assertEqual(len(state["detections"]), 1)
        self.assertEqual(state["detections"][0]["color"], 5)
        self.assertEqual(state["detections"][0]["center_px"], [70., 120.])

    def test_learned_digit_templates_are_used(self):
        templates={};patches={}
        for slot in [1,2,3]:
            patch=np.full((100,80,3),255,np.uint8)
            cv2.putText(patch,str(slot),(15,75),cv2.FONT_HERSHEY_SIMPLEX,2,(0,0,0),3,cv2.LINE_AA)
            templates[str(slot)]=[encode_digit(patch,[0,0,80,100])]
            patches[slot]=patch
        for slot,patch in patches.items():
            result,score=read_digit(patch,templates)
            self.assertEqual(result,slot)
            self.assertGreater(score,.8)

    def test_actual_qr_decoder_confirms_valid_task(self):
        if not hasattr(cv2,"QRCodeEncoder_create"):
            self.skipTest("This OpenCV build has no QR encoder for the fixture")
        qr=cv2.QRCodeEncoder_create().encode("156+123+516+231")
        qr=cv2.resize(qr,None,fx=8,fy=8,interpolation=cv2.INTER_NEAREST)
        qr=cv2.copyMakeBorder(qr,40,40,40,40,cv2.BORDER_CONSTANT,value=255)
        image=cv2.cvtColor(qr,cv2.COLOR_GRAY2BGR)
        engine=VisionEngine()
        settings=deepcopy(DEFAULTS);settings["detector"]["backend"]="color"
        engine.analyze(image,settings,1,True)
        _,obs=engine.analyze(image,settings,1.2,True)
        self.assertEqual(obs["qr"]["confirmed"],"156+123+516+231")


class Control(unittest.TestCase):
    def observation(self,**kwargs):
        value=Observation(1,1.,0.,0.,True,True,True)
        return replace(value,**kwargs)

    def test_stale_future_and_unvalidated_data_stop(self):
        for obs in [self.observation(received_at=0),self.observation(received_at=3),
                    self.observation(handeye_validated=False),self.observation(color_matches=False)]:
            self.assertEqual(Alignment().update(obs,1.1).state,"STOP")

    def test_duplicate_frame_does_not_settle(self):
        controller=Alignment(stable_frames=2)
        self.assertEqual(controller.update(self.observation(),1.1).state,"SETTLING")
        self.assertEqual(controller.update(self.observation(),1.11).state,"STOP")
        self.assertEqual(controller.update(self.observation(frame_id=2,received_at=1.12),1.13).state,"ALIGNED")

    def test_velocity_is_clamped_and_signed(self):
        result=Alignment().update(self.observation(error_forward_mm=100,error_left_mm=-100),1.1)
        self.assertGreater(result.forward_mm_s,0);self.assertLess(result.left_mm_s,0)
        self.assertAlmostEqual(np.hypot(result.forward_mm_s,result.left_mm_s),25)
        self.assertLessEqual(result.lease_ms,200)

    def test_old_action_id_and_ack_without_physical_verification_cannot_succeed(self):
        verifier=ActionVerifier("new",1)
        self.assertEqual(verifier.update(ActionFeedback("old",1.1,True,True,True),1.2),"WAIT")
        self.assertEqual(verifier.update(ActionFeedback("new",1.2,True,True,False),1.3),"FAULT_UNVERIFIED")
        self.assertEqual(verifier.update(ActionFeedback("new",1.3,True,True,True),1.4),"FAULT_UNVERIFIED")

    def test_verified_completion_and_timeout(self):
        self.assertEqual(ActionVerifier("a",1).update(ActionFeedback("a",1.1,True,True,True),1.2),"CONFIRMED")
        self.assertEqual(ActionVerifier("a",1,1).update(None,3),"FAULT_TIMEOUT")


class Persistence(unittest.TestCase):
    def test_settings_survive_restart_without_fabricating_calibration(self):
        with tempfile.TemporaryDirectory() as directory:
            settings=Settings(directory)
            settings.update(lambda d:d["colors"]["1"].update(learned=True))
            loaded=Settings(directory).snapshot()
            self.assertTrue(loaded["colors"]["1"]["learned"])
            self.assertIsNone(loaded["intrinsics"])
            self.assertEqual(loaded["planes"],{})
            self.assertFalse(Path(directory,"settings.json.tmp").exists())


if __name__=="__main__":
    unittest.main()
