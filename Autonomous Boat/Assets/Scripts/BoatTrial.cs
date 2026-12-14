using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;
using Bridge = BoatSim.ROS2;

[DefaultExecutionOrder(100)]
public class BoatTrial : MonoBehaviour
{
    public Transform buoys;
    public float gateX = 8f, halfWidth = 2f, crossCurrent = 0.25f;
    public enum Trial { Manual, Motion, GateSeries, Replay, CameraCheck, Flotation, LinkCheck }
    public Trial startup;
    public string replayCsv;
    BoatSimpleDifferential drive;
    Bridge bridge;
    Rigidbody body;
    Floaters[] floaters;
    Transform red, green;
    Renderer[] redShapes, greenShapes;
    Bounds hull;
    Vector3 startPosition;
    Quaternion startRotation;
    readonly List<(float time, Vector2 effort)> replay = new List<(float, Vector2)>();
    readonly Dictionary<Transform, (Vector3 position, bool active)> originalMarkers = new Dictionary<Transform, (Vector3, bool)>();
    float originalWind, originalRipple;
    Light sun;
    Quaternion initialSun;
    GameObject occluder;
    string lightingCase;
    int replayIndex, run;
    Trial active;
    float elapsed, lastSend, stopped;
    bool tracking, armed;
    int linkPhase;
    double phaseStart;
    StreamWriter linkLog;
    StreamWriter trace, truth;
    string folder;
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    void Start()
    {
        body = GetComponent<Rigidbody>();
        drive = GetComponent<BoatSimpleDifferential>();
        bridge = GetComponent<Bridge>();
        floaters = GetComponentsInChildren<Floaters>();
        startPosition = body.position;
        startRotation = body.rotation;
        var renderers = GetComponentsInChildren<MeshRenderer>();
        hull = new Bounds();
        bool first = true;
        foreach (var renderer in renderers)
        {
            Bounds b = renderer.localBounds;
            foreach (int i in new[] {-1, 1})
            foreach (int j in new[] {-1, 1})
            foreach (int k in new[] {-1, 1})
            {
                var corner = b.center + Vector3.Scale(b.extents, new Vector3(i,j,k));
                var point = transform.InverseTransformPoint(renderer.transform.TransformPoint(corner));
                if (first) { hull = new Bounds(point, Vector3.zero); first = false; }
                else hull.Encapsulate(point);
            }
        }
        if (!buoys || floaters.Length == 0 || !floaters[0].water || first)
        {
            Debug.LogError("Trial setup needs buoy markers, hull renderers and water probes.", this);
            enabled = false;
            return;
        }
        sun = RenderSettings.sun;
        if (!sun) sun = GameObject.Find("Sun")?.GetComponent<Light>();
        if (sun) initialSun = sun.transform.rotation;
        originalWind = floaters[0].water.largeWindSpeed;
        originalRipple = floaters[0].water.ripplesWindSpeed;
        foreach (Transform marker in buoys) originalMarkers.Add(marker, (marker.position, marker.gameObject.activeSelf));
        if (startup != Trial.Manual) Begin(startup);
    }

    void Update()
    {
        if (active != Trial.Manual) return;
        if (Input.GetKeyDown(KeyCode.F5)) Begin(Trial.Motion);
        if (Input.GetKeyDown(KeyCode.F6)) Begin(Trial.GateSeries);
        if (Input.GetKeyDown(KeyCode.F9)) Begin(Trial.Flotation);
        if (Input.GetKeyDown(KeyCode.F10)) Begin(Trial.LinkCheck);
        if (Input.GetKeyDown(KeyCode.F8)) Begin(Trial.CameraCheck);
        if (Input.GetKeyDown(KeyCode.F7)) Begin(Trial.Replay);
    }

    void Begin(Trial selected)
    {
        if ((selected == Trial.GateSeries || selected == Trial.CameraCheck || selected == Trial.LinkCheck) && !bridge.Ready)
        {
            Debug.LogWarning("Gate series requires a running ROS 2 bridge.");
            if (startup == selected) Invoke(nameof(RetryStartup), 1f);
            return;
        }
        if (selected == Trial.Replay)
        {
            replay.Clear();
            if (!File.Exists(replayCsv)) { Debug.LogError("Set replayCsv to a recorded motor CSV."); return; }
            foreach (var line in File.ReadLines(replayCsv).Skip(1))
            {
                var v = line.Split(',').Select(x => float.Parse(x, Inv)).ToArray();
                if (v.Length != 3 || v.Any(x => float.IsNaN(x) || float.IsInfinity(x)) ||
                    v[0] < 0 || (replay.Count > 0 && v[0] <= replay[replay.Count-1].time) ||
                    Mathf.Abs(v[1]) > 1 || Mathf.Abs(v[2]) > 1)
                    throw new InvalidDataException("Expected increasing time_s and two efforts in [-1,1].");
                replay.Add((v[0], new Vector2(v[1],v[2])));
            }
            if (replay.Count == 0) return;
        }
        active = selected;
        run = 0;
        folder = Path.Combine(Application.persistentDataPath, "trials",
                              DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fffffff", Inv));
        Directory.CreateDirectory(folder);
        Debug.Log("Boat trial output: " + folder);
        ResetRun();
    }

    void RetryStartup() { if (active == Trial.Manual) Begin(startup); }

    void ResetRun()
    {
        run++;
        lightingCase = "scene";
        if (sun) sun.transform.rotation = initialSun;
        elapsed = stopped = 0;
        replayIndex = 0;
        tracking = armed = false;
        lastSend = -2;
        drive.SetMode(false);
        drive.TrialOverride = true;
        drive.TrialEfforts = Vector2.zero;
        body.position = startPosition + (active == Trial.Flotation ? Vector3.up * 2 : Vector3.zero);
        body.rotation = startRotation;
        body.linearVelocity = body.angularVelocity = Vector3.zero;
        if (active == Trial.LinkCheck)
        {
            linkPhase = 0;
            bridge.SuppressOdometry = bridge.SuppressCommands = false;
            bridge.Mission(Array.Empty<Vector2>());
            linkLog = File.CreateText(Path.Combine(folder, "link.csv"));
            linkLog.WriteLine("event,wall_seconds");
        }
        if (active == Trial.GateSeries || active == Trial.CameraCheck)
        {
            bridge.Mission(Array.Empty<Vector2>());
            red = buoys.Find("Red buoy");
            green = buoys.Find("Green buoy");
            foreach (Transform marker in buoys) marker.gameObject.SetActive(marker == red || marker == green);
            redShapes = Place(red, gateX, -halfWidth);
            greenShapes = Place(green, gateX, halfWidth);
            if (active == Trial.CameraCheck)
            {
                green.gameObject.SetActive(false);
                var mount = bridge.front.transform;
                float offset = run == 2 ? -1.5f : run == 3 ? 1.5f : 0;
                var target = mount.TransformPoint(new Vector3(offset, 0, 5));
                red.position += target - Shape(redShapes).center;
                if (run == 4 && sun)
                {
                    lightingCase = "low_backlight";
                    sun.transform.rotation = Quaternion.LookRotation(-mount.forward + Vector3.down * 0.14f);
                }
                if (run == 5)
                {
                    lightingCase = "partial_occlusion";
                    var size = Shape(redShapes).size;
                    occluder = GameObject.CreatePrimitive(PrimitiveType.Cube);
                    occluder.name = "Camera test occluder";
                    occluder.GetComponent<Collider>().enabled = false;
                    occluder.transform.rotation = mount.rotation;
                    float width = Mathf.Max(0.01f, size.z * 0.25f);
                    occluder.transform.localScale = new Vector3(width, size.y * 0.65f, 0.02f);
                    occluder.transform.position = (mount.position + target) * 0.5f + mount.right * width * 0.5f;
                }
            }
        }
        foreach (var f in floaters)
        {
            f.water.largeWindSpeed = 0;
            f.water.ripplesWindSpeed = 0;
            f.currentVelocity = active == Trial.GateSeries && run > 3 ? Vector3.forward * crossCurrent : Vector3.zero;
        }
        Physics.SyncTransforms();
        trace = File.CreateText(Path.Combine(folder, $"run-{run}.csv"));
        truth = File.CreateText(Path.Combine(folder, $"truth-{run}.csv"));
        truth.WriteLine("sec,nsec,label,bearing_rad,depth_m");
        trace.WriteLine("t,sec,nsec,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,port,starboard,status,clearance,gate_offset,min_x,max_x,left_edge,right_edge,opening_min_z,opening_max_z,bow_depth,stern_depth");
        File.WriteAllText(Path.Combine(folder, $"settings-{run}.txt"), FormattableString.Invariant(
            $"trial={active}\nmass={body.mass}\ndt={Time.fixedDeltaTime}\nstart={startPosition:F4}\nrotation={startRotation:F4}\nfloaters={floaters.Length}\nlighting={lightingCase}\nwind=0\nrippleWind=0\ncurrentZ={floaters[0].currentVelocity.z}\ngateX={gateX}\ngateHalfWidth={halfWidth}\nhullSize={hull.size:F4}\n"));
    }

    Renderer[] Place(Transform marker, float forward, float lateral)
    {
        var shapes = marker.GetComponentsInChildren<Renderer>();
        var center = Shape(shapes).center;
        marker.position += new Vector3(forward - center.x, 0, lateral - center.z);
        return shapes;
    }

    static Bounds Shape(Renderer[] renderers)
    {
        Bounds b = renderers[0].bounds;
        foreach (var r in renderers) b.Encapsulate(r.bounds);
        return b;
    }

    public void RecordTruth(Camera eye, int sec, uint nsec)
    {
        if ((active != Trial.GateSeries && active != Trial.CameraCheck) || truth == null) return;
        truth.WriteLine($"{sec},{nsec},frame,,");
        WriteTarget(eye, sec, nsec, "red", Shape(redShapes).center);
        if (green.gameObject.activeSelf) WriteTarget(eye, sec, nsec, "green", Shape(greenShapes).center);
    }

    void WriteTarget(Camera eye, int sec, uint nsec, string label, Vector3 center)
    {
        var uv = eye.WorldToViewportPoint(center);
        if (uv.z <= eye.nearClipPlane || uv.z >= eye.farClipPlane ||
            uv.x < 0 || uv.x > 1 || uv.y < 0 || uv.y > 1) return;
        var p = eye.transform.InverseTransformPoint(center);
        truth.WriteLine(FormattableString.Invariant($"{sec},{nsec},{label},{Mathf.Atan2(p.x,p.z):R},{p.z:R}"));
    }

    void FixedUpdate()
    {
        if (active == Trial.Manual || trace == null) return;
        elapsed += Time.fixedDeltaTime;
        var p = body.position;
        var q = body.rotation;
        var v = body.linearVelocity;
        var w = body.angularVelocity;
        var e = drive.Efforts;
        var bounds = WorldHull();
        float clearance = float.NaN;
        float openingMin = float.NaN, openingMax = float.NaN;
        if (active == Trial.GateSeries || active == Trial.LinkCheck)
        {
            if (active == Trial.GateSeries)
            {
                var redBounds = Shape(redShapes);
                var greenBounds = Shape(greenShapes);
                clearance = Mathf.Min(Clearance(redBounds), Clearance(greenBounds));
                openingMin = redBounds.max.z;
                openingMax = greenBounds.min.z;
            }
            // A disabled controller acknowledges the reset before receiving the new mission.
            if (!armed && bridge.Status == "autonomy_disabled") armed = true;
            if (bridge.Status == "tracking" && armed) tracking = true;
            if (!tracking && elapsed - lastSend > 1)
            {
                lastSend = elapsed;
                if (armed && elapsed > 4)
                {
                    bridge.Mission(active == Trial.LinkCheck ? new[] { new Vector2(100, 0) } :
                        new[] { new Vector2(gateX + 3, 0), new Vector2(gateX + 3, 4) });
                    drive.TrialOverride = false;
                }
                else bridge.Mission(Array.Empty<Vector2>());
            }
        }
        float bow = 0, stern = 0;
        int nBow = 0, nStern = 0;
        foreach (var f in floaters)
        {
            if (f.transform.localPosition.x > hull.center.x) { bow += f.SampledDepth; nBow++; }
            else { stern += f.SampledDepth; nStern++; }
        }
        trace.WriteLine(FormattableString.Invariant($"{elapsed:R},{bridge.StampSec},{bridge.StampNsec},{p.x:R},{p.y:R},{p.z:R},{q.x:R},{q.y:R},{q.z:R},{q.w:R},{v.x:R},{v.y:R},{v.z:R},{w.x:R},{w.y:R},{w.z:R},{e.x:R},{e.y:R},{bridge.Status},{clearance:R},{bounds.center.x-gateX:R},{bounds.min.x:R},{bounds.max.x:R},{bounds.min.z:R},{bounds.max.z:R},{openingMin:R},{openingMax:R},{bow/Math.Max(1,nBow):R},{stern/Math.Max(1,nStern):R}"));
        if (active == Trial.LinkCheck)
        {
            CheckLink(e);
        }
        else if (active == Trial.Flotation)
        {
            if (elapsed >= 10 && elapsed < 10 + Time.fixedDeltaTime)
                body.rotation *= Quaternion.AngleAxis(8, Vector3.right);
            if (elapsed > 20) EndRun(1);
        }
        else if (active == Trial.CameraCheck)
        {
            if (elapsed > 6) EndRun(5);
        }
        else if (active == Trial.Motion)
        {
            if (elapsed < 4) drive.TrialEfforts = Vector2.zero;
            else if (elapsed < 10) drive.TrialEfforts = Vector2.one;
            else if (elapsed < 16) drive.TrialEfforts = Vector2.zero;
            else if (elapsed < 24) drive.TrialEfforts = new Vector2(0,1);
            else drive.TrialEfforts = Vector2.zero;
            if (elapsed >= 26 && elapsed < 26 + Time.fixedDeltaTime)
                body.rotation *= Quaternion.AngleAxis(8, Vector3.right);
            if (elapsed > 32) EndRun(2);
        }
        else if (active == Trial.Replay)
        {
            while (replayIndex < replay.Count && replay[replayIndex].time <= elapsed)
                drive.TrialEfforts = replay[replayIndex++].effort;
            if (elapsed > replay[replay.Count-1].time) drive.TrialEfforts = Vector2.zero;
            if (elapsed > replay[replay.Count-1].time + 10) EndRun(1);
        }
        else
        {
            bool complete = tracking && bridge.Status == "mission_complete";
            stopped = complete && e == Vector2.zero && v.magnitude < 0.05f ? stopped + Time.fixedDeltaTime : 0;
            if (stopped >= 1 || elapsed > 90) EndRun(6);
        }
    }

    void CheckLink(Vector2 effort)
    {
        double now = Time.realtimeSinceStartupAsDouble;
        bool driving = tracking && bridge.Status == "tracking" && effort.sqrMagnitude > 0;
        if (linkPhase == 0 && driving)
        {
            bridge.SuppressOdometry = true;
            phaseStart = now;
            linkPhase++;
        }
        else if (linkPhase == 1 && bridge.Status == "stale_pose" && effort == Vector2.zero)
        {
            linkLog.WriteLine(FormattableString.Invariant($"odometry_loss_to_neutral,{now-phaseStart:R}"));
            bridge.SuppressOdometry = false;
            linkPhase++;
        }
        else if (linkPhase == 2 && driving)
        {
            bridge.SuppressCommands = true;
            phaseStart = now;
            linkPhase++;
        }
        else if (linkPhase == 3 && effort == Vector2.zero)
        {
            linkLog.WriteLine(FormattableString.Invariant($"command_loss_to_neutral,{now-phaseStart:R}"));
            bridge.SuppressCommands = false;
            linkPhase++;
        }
        else if (linkPhase == 4 && driving)
        {
            bridge.Mission(Array.Empty<Vector2>());
            phaseStart = now;
            linkPhase++;
        }
        else if (linkPhase == 5 && !drive.Autonomous && effort == Vector2.zero)
        {
            linkLog.WriteLine(FormattableString.Invariant($"mode_disable_to_neutral,{now-phaseStart:R}"));
            EndRun(1);
            return;
        }
        if (elapsed > 45)
        {
            linkLog.WriteLine($"timeout_phase_{linkPhase},");
            EndRun(1);
        }
    }

    Bounds WorldHull()
    {
        var x = transform.TransformVector(Vector3.right * hull.extents.x);
        var y = transform.TransformVector(Vector3.up * hull.extents.y);
        var z = transform.TransformVector(Vector3.forward * hull.extents.z);
        var extents = new Vector3(Mathf.Abs(x.x) + Mathf.Abs(y.x) + Mathf.Abs(z.x),
                                  Mathf.Abs(x.y) + Mathf.Abs(y.y) + Mathf.Abs(z.y),
                                  Mathf.Abs(x.z) + Mathf.Abs(y.z) + Mathf.Abs(z.z));
        return new Bounds(transform.TransformPoint(hull.center), 2 * extents);
    }

    float Clearance(Bounds marker)
    {
        var world = marker.center;
        var local = transform.InverseTransformPoint(world);
        local.y = hull.center.y;
        float radius = Mathf.Max(marker.extents.x, marker.extents.z);
        return Mathf.Sqrt(hull.SqrDistance(local)) - radius;
    }

    void EndRun(int count)
    {
        CloseFiles();
        if (run < count) { ResetRun(); return; }
        Restore();
        Debug.Log("Finished boat trials: " + folder);
    }

    void Restore()
    {
        if (active == Trial.GateSeries || active == Trial.LinkCheck)
            bridge.Mission(Array.Empty<Vector2>());
        drive.SetMode(false);
        drive.TrialOverride = false;
        bridge.SuppressOdometry = bridge.SuppressCommands = false;
        foreach (var f in floaters)
        {
            f.currentVelocity = Vector3.zero;
            f.water.largeWindSpeed = originalWind;
            f.water.ripplesWindSpeed = originalRipple;
        }
        foreach (var pair in originalMarkers)
        {
            pair.Key.position = pair.Value.position;
            pair.Key.gameObject.SetActive(pair.Value.active);
        }
        if (sun) sun.transform.rotation = initialSun;
        if (occluder) Destroy(occluder);
        active = Trial.Manual;
    }

    void CloseFiles()
    {
        linkLog?.Dispose(); linkLog = null;
        trace?.Dispose(); truth?.Dispose();
        trace = truth = null;
    }

    void OnDisable()
    {
        CloseFiles();
        if (active != Trial.Manual && gameObject.activeInHierarchy && drive && bridge)
            Restore();
    }
}
