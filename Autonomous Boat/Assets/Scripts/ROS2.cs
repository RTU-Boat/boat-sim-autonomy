using UnityEngine;
#if UNITY_EDITOR_WIN || (UNITY_STANDALONE_WIN && !UNITY_EDITOR)
using global::ROS2;
using System.Diagnostics;
using Twist = geometry_msgs.msg.Twist;
using Odometry = nav_msgs.msg.Odometry;
#endif

namespace BoatSim
{
    [DefaultExecutionOrder(-100)]
    public class ROS2 : MonoBehaviour
    {
        public bool SuppressOdometry { get; set; }
        public bool SuppressCommands { get; set; }
        public Camera front;
        [Min(16)] public int imageWidth = 640;
        [Min(16)] public int imageHeight = 384;
        [Range(1, 179)] public float horizontalFov = 90f;
        public int StampSec { get; private set; }
        public uint StampNsec { get; private set; }
        public string Status { get; private set; } = "";
#if UNITY_EDITOR_WIN || (UNITY_STANDALONE_WIN && !UNITY_EDITOR)
        ROS2UnityComponent runtime;
        ROS2Node node;
        Publisher<Odometry> odom;
        Publisher<nav_msgs.msg.Path> paths;
        Publisher<std_msgs.msg.Bool> modes;
        BoatSimpleDifferential drive;
        BoatSensor sensor;
        readonly object mailbox = new object();
        bool mode, modeChanged, received;
        float surge, yaw;
        long arrival;
        string status = "";
        public bool Ready => node != null;

        void Start()
        {
            drive = GetComponent<BoatSimpleDifferential>();
            runtime = gameObject.AddComponent<ROS2UnityComponent>();
        }

        void Connect()
        {
            node = runtime.CreateNode("unity_boat");
            odom = node.CreatePublisher<Odometry>("/boat/state/odometry");
            paths = node.CreatePublisher<nav_msgs.msg.Path>("/boat/mission/waypoints");
            modes = node.CreatePublisher<std_msgs.msg.Bool>("/boat/mode/autonomous");
            node.CreateSubscription<std_msgs.msg.Bool>("/boat/mode/autonomous", msg =>
            {
                lock (mailbox)
                {
                    if (mode == msg.Data) return;
                    mode = msg.Data;
                    modeChanged = true;
                    received = false;
                }
            });
            node.CreateSubscription<Twist>("/boat/cmd_vel_autonomy", msg =>
            {
                lock (mailbox)
                {
                    if (!mode) return;
                    surge = (float)msg.Linear.X;
                    yaw = (float)msg.Angular.Z;
                    if (float.IsNaN(surge) || float.IsInfinity(surge) || float.IsNaN(yaw) || float.IsInfinity(yaw)) surge = yaw = 0;
                    arrival = Stopwatch.GetTimestamp();
                    received = true;
                }
            });
            node.CreateSubscription<std_msgs.msg.String>("/boat/autonomy/status", msg =>
            {
                lock (mailbox) status = msg.Data;
            });
            sensor = gameObject.AddComponent<BoatSensor>();
            sensor.Initialize(front, node, imageWidth, imageHeight, horizontalFov);
        }

        void FixedUpdate()
        {
            if (!runtime || !runtime.Ok()) return;
            if (node == null) Connect();
            lock (mailbox)
            {
                Status = status;
                if (modeChanged)
                {
                    drive.SetMode(mode);
                    modeChanged = false;
                }
                if (received)
                {
                    double age = (Stopwatch.GetTimestamp() - arrival) / (double)Stopwatch.Frequency;
                    if (!SuppressCommands) drive.SetDemand(surge, yaw, 0.5 - age);
                    received = false;
                }
            }
            var body = drive.rb;
            var msg = new Odometry();
            msg.Header.Frame_id = "odom";
            msg.Child_frame_id = "base_link";
            node.clock.UpdateROSClockTime(msg.Header.Stamp);
            StampSec = msg.Header.Stamp.Sec;
            StampNsec = msg.Header.Stamp.Nanosec;
            Vector3 p = body.position;
            msg.Pose.Pose.Position.X = p.x;
            msg.Pose.Pose.Position.Y = p.z;
            msg.Pose.Pose.Position.Z = p.y;
            Quaternion q = body.rotation;
            var rotation = msg.Pose.Pose.Orientation;
            rotation.X = -q.x;
            rotation.Y = -q.z;
            rotation.Z = -q.y;
            rotation.W = q.w;
            Vector3 v = transform.InverseTransformDirection(body.GetPointVelocity(body.position));
            Vector3 w = transform.InverseTransformDirection(body.angularVelocity);
            var twist = msg.Twist.Twist;
            twist.Linear.X = v.x;
            twist.Linear.Y = v.z;
            twist.Linear.Z = v.y;
            twist.Angular.X = -w.x;
            twist.Angular.Y = -w.z;
            twist.Angular.Z = -w.y;
            if (!SuppressOdometry) odom.Publish(msg);
        }

        public void Mission(Vector2[] points)
        {
            if (!Ready) return;
            var path = new nav_msgs.msg.Path();
            path.Header.Frame_id = "odom";
            node.clock.UpdateROSClockTime(path.Header.Stamp);
            var poses = new geometry_msgs.msg.PoseStamped[points.Length];
            for (int i = 0; i < points.Length; i++)
            {
                var pose = new geometry_msgs.msg.PoseStamped();
                pose.Header.Frame_id = "odom";
                pose.Pose.Position.X = points[i].x;
                pose.Pose.Position.Y = points[i].y;
                pose.Pose.Orientation.W = 1;
                poses[i] = pose;
            }
            path.Poses = poses;
            paths.Publish(path);
            modes.Publish(new std_msgs.msg.Bool { Data = points.Length > 0 });
        }

        void OnDestroy()
        {
            if (runtime && node != null) runtime.RemoveNode(node);
        }
#else
        public bool Ready => false;
        public void Mission(Vector2[] points) {}
#endif
    }
}
