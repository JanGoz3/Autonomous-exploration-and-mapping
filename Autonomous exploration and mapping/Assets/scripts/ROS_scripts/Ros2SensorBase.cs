using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.BuiltinInterfaces;

public abstract class Ros2SensorBase : MonoBehaviour
{
    [Header("Timing")]
    public float publishRateHz = 10f;

    [Header("Frame")]
    public string frameId = "base_link";

    protected ROSConnection ros;
    protected int tickCounter;
    protected int ticksPerPublish;

    protected virtual void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();

        float physicsRate = 1f / Time.fixedDeltaTime;
        ticksPerPublish = Mathf.Max(1, Mathf.RoundToInt(physicsRate / publishRateHz));
        tickCounter = 0;

        RegisterPublishers();
    }

    protected virtual void FixedUpdate()
    {
        tickCounter++;
        if (tickCounter >= ticksPerPublish)
        {
            tickCounter = 0;
            Publish();
        }
    }

    protected TimeMsg GetCurrentRosTime()
    {
        if (RosTimeManager.Instance != null)
            return RosTimeManager.Instance.CurrentRosTime;

        // Fallback if RosTimeManager not present
        double t = Time.fixedTimeAsDouble;
        int sec = (int)System.Math.Floor(t);
        uint nanosec = (uint)((t - sec) * 1e9);
        return new TimeMsg(sec, nanosec);
    }

    protected float SampleGaussian(float mean = 0f, float stdDev = 1f)
    {
        float u1 = Mathf.Max(1e-6f, Random.value);
        float u2 = Random.value;
        return mean + stdDev * Mathf.Sqrt(-2f * Mathf.Log(u1)) * Mathf.Cos(2f * Mathf.PI * u2);
    }

    protected abstract void RegisterPublishers();
    protected abstract void Publish();
}
