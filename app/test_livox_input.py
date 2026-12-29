"""Synthetic ROS driver messages and an injected executor. No hardware needed."""
from dataclasses import FrozenInstanceError
import math
import sys
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

if __package__:
    from . import livox_input as src
else:
    import livox_input as src


def message(i=0,stamp=None):
    ns = 1_000_000_000+i*100_000_000 if stamp is None else stamp
    header = NS(frame_id="livox_frame",stamp=NS(sec=ns//10**9,nanosec=ns%10**9))
    return NS(header=header,point_num=3,lidar_id=17,timebase=ns,points=[
        NS(offset_time=0,x=1.5,y=2.,z=-.1,tag=1),
        NS(offset_time=40000000,x=-1.,y=0.,z=0.,tag=16),
        NS(offset_time=99000000,x=0.,y=0.,z=0.,tag=255)])


def stream():
    obj = src._Stream("livox_frame",17)
    obj.put(message(0),100.,b'only')
    obj.put(message(1),100.1,b'only')
    return obj


class Frames(unittest.TestCase):
    def test_arrival_and_read_only_arrays(self):
        obj = src._Stream("livox_frame",17)
        obj.put(message(),100.,b'only')
        with self.assertRaisesRegex(ValueError,"two fresh"):
            obj.snapshot(100.)
        obj.put(message(1),100.1,b'only')
        cloud = obj.snapshot(100.12)
        self.assertEqual((cloud.ordinal,cloud.generation),(2,0))
        self.assertEqual((cloud.stamp_ns,cloud.received,cloud.span_s),(1100000000,100.1,.099))
        self.assertEqual(cloud.tags.dtype,np.uint8)
        self.assertEqual(cloud.tags.tolist(),[1,16,255])
        self.assertEqual(cloud.points.tolist(),[[1.5,2.,-.1],[-1.,0.,0.],[0.,0.,0.]])
        with self.assertRaises(ValueError):
            cloud.points[1,0] = 4
        with self.assertRaises(FrozenInstanceError):
            cloud.ordinal = 4

    def test_type_and_identity(self):
        for path,value in [
            ("point_num",False),("point_num",4),("point_num",10**8),("lidar_id",True),
            ("lidar_id",21),("header.frame_id","other_device"),("header.stamp.nanosec",1),
            ("timebase",0),("timebase",1100000000),("timebase",1198000000),
            ("point.x",math.inf),("point.y",True),("point.z",float("nan")),("point.y","0"),
            ("point.offset_time",1),("point.offset_time",400000000),("point.tag",256)]:
            obj=stream()
            msg=message(2)
            dst=msg
            for key in path.split(".")[:-1]:
                dst=dst.points[0] if key=="point" else getattr(dst,key)
            setattr(dst,path.split(".")[-1],value)
            obj.put(msg,100.2,b'only')
            obj.put(message(3),100.3,b'only')
            with self.subTest(path=path,value=value),self.assertRaises(ValueError):
                obj.snapshot(100.3)

    def test_publisher_lock_and_repeated_time(self):
        for gid,ts in [(b"",100.2),(b"other",100.2),(b"only",100.1)]:
            obj=stream()
            obj.put(message(2),ts,gid)
            with self.assertRaises(ValueError):
                obj.snapshot(ts)

    def test_stall_and_recovery(self):
        obj=stream()
        with self.assertRaises(ValueError):
            obj.snapshot(100.39)
        obj.put(message(6),100.6,b'only')
        with self.assertRaises(ValueError):
            obj.snapshot(100.61)
        obj.put(message(7),100.7,b'only')
        c=obj.snapshot(100.71)
        self.assertEqual(c.generation,1)
        self.assertEqual(c.ordinal,4)
        obj.put(message(15),101.5,b'only')
        with self.assertRaises(ValueError):
            obj.snapshot(101.51)
        obj.put(message(16),101.6,b'only')
        self.assertEqual(obj.snapshot(101.61).generation,2)

    def test_no_reset_of_clock_on_gap(self):
        obj=stream()
        with self.assertRaises(ValueError):
            obj.snapshot(101.)
        obj.put(message(0),101.1,b'only')
        self.assertTrue(obj.fatal)

    def test_drift(self):
        obj=stream()
        for i in range(2,8):
            obj.put(message(i),100.+i*.20,b'only')
        with self.assertRaisesRegex(ValueError,"drift"):
            obj.snapshot(101.41)


class Node:
    def __init__(self):
        self.sim=self.clocks=False
        self.sources=[NS(topic_type=src.MESSAGE_TYPE,endpoint_gid=[11,2,3,4])]
        self.closed=False

    def get_parameter(self,name):
        return NS(value=self.sim)
    def count_publishers(self,topic):
        return int(self.clocks)
    def get_publishers_info_by_topic(self,topic):
        return self.sources
    def create_subscription(self,kind,topic,callback,qos):
        self.subscription=(kind,topic,callback,qos)
    def destroy_node(self):
        self.closed=True


class Subscriber(unittest.TestCase):
    def test_reject_foreign_and_simulated_feeds(self):
        for attr,value in [("sim",True),("clocks",True),("sources",Node().sources*2),
                           ("sources",[NS(topic_type="different",endpoint_gid=[1])]),
                           ("sources",[NS(topic_type=src.MESSAGE_TYPE,endpoint_gid=[0])])]:
            node=Node()
            setattr(node,attr,value)
            with self.assertRaises(ValueError):
                src._publisher(node,"/lidar")
        node=Node()
        self.assertEqual(src._publisher(node,"/lidar"),bytes([11,2,3,4]))
        node.sources=[]
        self.assertIsNone(src._publisher(node,"/lidar"))

    def test_dds_age_and_gid(self):
        src._delivery({"source_timestamp":999999999},b"only",1000000000)
        src._delivery(NS(source_timestamp=999999999,publisher_gid=b"only\0"),b"only",1000000000)
        for info in [{},{"source_timestamp":1},{"source_timestamp":1000000001},
                     {"source_timestamp":999999999,"publisher_gid":b"other"}]:
            with self.assertRaises(ValueError):
                src._delivery(info,b"only",1000000000)

    def test_configuration_and_missing_ros(self):
        for cfg in [("bad","livox",0),("/bad/","livox",0),("/ok","",0),
                    ("/ok","frame",256),("/ok","frame",False)]:
            with self.assertRaises(ValueError):
                src.ROSFeed(*cfg)
        sensor=src.ROSFeed("/livox/lidar","livox_frame",17)
        with patch.dict(sys.modules,{"rclpy":None}):
            with self.assertRaisesRegex(ValueError,"ROS 2"):
                sensor.start()
        with self.assertRaises(ValueError):
            sensor.snapshot()
        sensor.close()

    def test_subscribe_and_close(self):
        node=Node()
        done=threading.Event()
        class Executor:
            def __init__(self,context):
                self.index=0
            def add_node(self,node):
                self.node=node
            def spin_once(self,timeout_sec):
                if self.index<2:
                    self.node.subscription[2](message(self.index),{"source_timestamp":time.time_ns()})
                    self.index+=1
                else:
                    done.set()
                time.sleep(.01)
            def shutdown(self,timeout_sec):
                self.closed=True
        class Context:
            def init(self,args):
                self.open=True
            def ok(self):
                return self.open
            def shutdown(self):
                self.open=False
        feed=src.ROSFeed("/livox/lidar","livox_frame",17)
        api=(Context,lambda *a,**kw:node,Executor,object,None)
        try:
            with patch.object(src,"_imports",return_value=api):
                feed.start()
            self.assertTrue(done.wait(1.))
            self.assertEqual(feed.snapshot().ordinal,2)
            self.assertEqual(node.subscription[1],"/livox/lidar")
            with self.assertRaises(ValueError):
                feed.start()
        finally:
            feed.close()
        self.assertTrue(node.closed)
        with self.assertRaises(ValueError):
            feed.snapshot()


if __name__=="__main__":
    unittest.main()
