using System;
using System.IO;
using UnityEngine;

// Installed only into the isolated baseline export.
[DefaultExecutionOrder(-100)]
public class BaselineRecorder : MonoBehaviour
{
    static float t;
    int run;
    Rigidbody body;
    Vector3 start;
    Quaternion rotation;
    StreamWriter trace;
    string folder;

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Attach()
    {
        var drive = FindFirstObjectByType<BoatSimpleDifferential>();
        if (drive) drive.gameObject.AddComponent<BaselineRecorder>();
    }

    public static bool Key(KeyCode key)
    {
        bool straight = t >= 4 && t < 10, turn = t >= 16 && t < 24;
        return (key == KeyCode.UpArrow && (straight || turn)) || (key == KeyCode.LeftArrow && turn);
    }

    void Start()
    {
        body = GetComponent<Rigidbody>();
        start = body.position;
        rotation = body.rotation;
        var water = FindFirstObjectByType<UnityEngine.Rendering.HighDefinition.WaterSurface>();
        folder = Path.Combine(Application.persistentDataPath, "baseline", DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fffffff"));
        Directory.CreateDirectory(folder);
        File.WriteAllText(Path.Combine(folder, "settings.txt"), FormattableString.Invariant(
            $"revision=68bd95b\nmass={body.mass}\ndt={Time.fixedDeltaTime}\nstart={start:F4}\nrotation={rotation:F4}\nfloaters={GetComponentsInChildren<Floaters>().Length}\noriginalWind={water.largeWindSpeed}\noriginalRippleWind={water.ripplesWindSpeed}\ntrialWind=0\ntrialRippleWind=0\n"));
        water.largeWindSpeed = water.ripplesWindSpeed = 0;
        ResetRun();
    }

    void ResetRun()
    {
        run++;
        t = 0;
        body.position = start;
        body.rotation = rotation;
        body.linearVelocity = body.angularVelocity = Vector3.zero;
        Physics.SyncTransforms();
        trace = File.CreateText(Path.Combine(folder, $"run-{run}.csv"));
        trace.WriteLine("t,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,up,left");
    }

    void FixedUpdate()
    {
        t += Time.fixedDeltaTime;
        var p = body.position;
        var q = body.rotation;
        var v = body.linearVelocity;
        var w = body.angularVelocity;
        trace.WriteLine(FormattableString.Invariant($"{t:R},{p.x:R},{p.y:R},{p.z:R},{q.x:R},{q.y:R},{q.z:R},{q.w:R},{v.x:R},{v.y:R},{v.z:R},{w.x:R},{w.y:R},{w.z:R},{Key(KeyCode.UpArrow)},{Key(KeyCode.LeftArrow)}"));
        if (t < 32) return;
        trace.Dispose();
        if (run == 1) ResetRun();
        else { enabled = false; Debug.Log("Baseline traces: " + folder); }
    }

    void OnDestroy() { trace?.Dispose(); }
}
