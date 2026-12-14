using UnityEngine;

public class BoatSimpleDifferential : MonoBehaviour
{
    public Rigidbody rb;
    public Transform portMotor;
    public Transform starboardMotor;
    public float maxForwardThrust = 50f; // Combined motor force, N
    public float surgeGain = 1.4f;
    public float yawGain = 1.2f;
    [Min(0.01f)] public float maximumSurgeTarget = 2f;
    [Min(0.01f)] public float maximumYawRateTarget = 2f;
    public Vector2 Efforts { get; private set; }
    public bool Autonomous { get; private set; }
    public bool TrialOverride { get; set; }
    public Vector2 TrialEfforts { get; set; }
    Vector2 demand;
    double expires;

    void Awake()
    {
        if (!portMotor) portMotor = transform.Find("Motor Left");
        if (!starboardMotor) starboardMotor = transform.Find("Motor Right");
        if (!rb || !portMotor || !starboardMotor)
        {
            Debug.LogError("Boat drive requires a hull and both motor transforms.", this);
            enabled = false;
        }
    }

    public void SetMode(bool autonomous)
    {
        Autonomous = autonomous;
        demand = Vector2.zero;
        expires = 0;
    }

    public void SetDemand(float surge, float yaw, double secondsRemaining)
    {
        demand = new Vector2(Mathf.Clamp(surge, -maximumSurgeTarget, maximumSurgeTarget),
                             Mathf.Clamp(yaw, -maximumYawRateTarget, maximumYawRateTarget));
        expires = Time.realtimeSinceStartupAsDouble + secondsRemaining;
    }

    void FixedUpdate()
    {
        if (TrialOverride)
            Efforts = TrialEfforts;
        else if (Autonomous)
        {
            Efforts = Vector2.zero;
            if (Time.realtimeSinceStartupAsDouble < expires && demand.sqrMagnitude > 0)
            {
                float surge = Vector3.Dot(rb.linearVelocity, transform.right);
                float leftYaw = -Vector3.Dot(rb.angularVelocity, transform.up);
                Efforts = Mix((demand.x - surge) * surgeGain, (demand.y - leftYaw) * yawGain);
            }
        }
        else
        {
            int throttle = Key(KeyCode.UpArrow) - Key(KeyCode.DownArrow);
            int steer = Key(KeyCode.LeftArrow) - Key(KeyCode.RightArrow);
            Efforts = Mix(throttle, steer);
        }
        Apply(portMotor, Efforts.x);
        Apply(starboardMotor, Efforts.y);
    }

    static int Key(KeyCode key) => Input.GetKey(key) ? 1 : 0;

    static Vector2 Mix(float forward, float left)
    {
        Vector2 pair = new Vector2(forward - left, forward + left);
        return pair / Mathf.Max(1f, Mathf.Max(Mathf.Abs(pair.x), Mathf.Abs(pair.y)));
    }

    void Apply(Transform motor, float effort)
    {
        rb.AddForceAtPosition(transform.right * (0.5f * maxForwardThrust * Mathf.Clamp(effort, -1, 1)),
                              motor.position, ForceMode.Force);
    }
}
