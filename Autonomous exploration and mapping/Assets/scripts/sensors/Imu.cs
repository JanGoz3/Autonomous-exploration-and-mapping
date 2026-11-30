using UnityEngine;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;

public class Imu : Ros2SensorBase
{
    [Header("Timing (Hz)")]
    public float publishRate = 50f;
    protected override float PublishRateHz => publishRate; 
    [Header("Frame")]
    public string frameId = "imu_link";
    [Header("ROS Topic")]
    public string topic = "/imu/data";

    [Header("Car Rigidbody")]
    public Rigidbody carRigidbody;

    [Header("MPU9255 Params (accel in g, gyro in deg/s)")]
    public float accelNoiseStdDev = 0.005f;
    public float accelSpeedNoiseMultiplier = 0.15f;
    public float gyroNoiseStdDev = 0.15f;
    public Vector3 gyroBiasDeg = new Vector3(0.79f, 0.73f, 1.46f);
    public Vector3 accelBiasG = new Vector3(0f, 0f, 0.04f); 

    [Header("Preview (ROS FLU: m/s^2 and rad/s)")]
    public Vector3 cachedAccelerometer = Vector3.zero;
    public Vector3 cachedGyroscope = Vector3.zero;

    private const float G = 9.81f;
    private float lastUpdateTime = -1f;
    private Vector3 lastVelocity;
    private ImuMsg msg;

    protected override void Start()
    {
        base.Start();

        if (!carRigidbody)
        {
            Debug.LogError("[Imu] No Rigidbody assigned or found in parent.");
            enabled = false;
            return;
        }

        lastVelocity = carRigidbody.GetPointVelocity(transform.position);

        msg = new ImuMsg
        {
            orientation_covariance = new double[9],
            angular_velocity_covariance = new double[9],
            linear_acceleration_covariance = new double[9]
        };

        // Tell ROS 2 that orientation is not provided by this raw accel+gyro sensor
        msg.orientation_covariance[0] = -1.0;

        // This is "margin of error" score attached to every sensor message so 
        // ekf_node knows how much to trust that sensor compared to others
        float gyroStdRad = gyroNoiseStdDev * Mathf.Deg2Rad;
        double gyroVar = Mathf.Max(gyroStdRad * gyroStdRad, 1e-4f);
        msg.angular_velocity_covariance[0] = gyroVar;
        msg.angular_velocity_covariance[4] = gyroVar;
        msg.angular_velocity_covariance[8] = gyroVar;

        float accelStdMS2 = accelNoiseStdDev * G;
        double accelVar = Mathf.Max(accelStdMS2 * accelStdMS2, 1e-3f);
        msg.linear_acceleration_covariance[0] = accelVar;
        msg.linear_acceleration_covariance[4] = accelVar;
        msg.linear_acceleration_covariance[8] = accelVar;
    }

    protected override void RegisterPublishers()
    {
        ros.RegisterPublisher<ImuMsg>(topic);
    }

    protected override void Publish()
    {
        if (!carRigidbody) return;

        float now = Time.fixedTime;
        float dt = (lastUpdateTime < 0f) ? Time.fixedDeltaTime : (now - lastUpdateTime);
        lastUpdateTime = now;
        if (dt <= 0f) return;

        UpdateSensorHardware(dt);

        msg.header = new HeaderMsg { stamp = GetCurrentRosTime(), frame_id = frameId };

        msg.linear_acceleration.x = cachedAccelerometer.x;
        msg.linear_acceleration.y = cachedAccelerometer.y;
        msg.linear_acceleration.z = cachedAccelerometer.z;

        msg.angular_velocity.x = cachedGyroscope.x;
        msg.angular_velocity.y = cachedGyroscope.y;
        msg.angular_velocity.z = cachedGyroscope.z;

        ros.Publish(topic, msg);
    }

    public Vector3 GetAccelerometer() => cachedAccelerometer;
    public Vector3 GetGyroscope() => cachedGyroscope;

    private void UpdateSensorHardware(float dt)
    {
        Vector3 currentVelocity = carRigidbody.GetPointVelocity(transform.position);
        Vector3 acceleration = (currentVelocity - lastVelocity) / dt;
        lastVelocity = currentVelocity;

        // Specific force = acceleration - gravity (+9.81 m/s^2 on +Z when flat and still)
        acceleration -= Physics.gravity;

        Vector3 localAccel = transform.InverseTransformDirection(acceleration);
        Vector3 localGyroRad = transform.InverseTransformDirection(carRigidbody.angularVelocity);

        // Unity (LH: X-right, Y-up, Z-forward) -> ROS FLU (RH: X-forward, Y-left, Z-up)
        Vector3 rosAccel = new Vector3(localAccel.z, -localAccel.x, localAccel.y);
        Vector3 rosGyro = new Vector3(-localGyroRad.z, localGyroRad.x, -localGyroRad.y);

        float currentSpeed = currentVelocity.magnitude;
        float dynamicAccelStdMS2 = (accelNoiseStdDev + currentSpeed * accelSpeedNoiseMultiplier) * G;
        float gyroStdRad = gyroNoiseStdDev * Mathf.Deg2Rad;

        cachedAccelerometer = new Vector3(
            rosAccel.x + accelBiasG.x * G + SampleGaussian(0f, dynamicAccelStdMS2),
            rosAccel.y + accelBiasG.y * G + SampleGaussian(0f, dynamicAccelStdMS2),
            rosAccel.z + accelBiasG.z * G + SampleGaussian(0f, dynamicAccelStdMS2)
        );

        cachedGyroscope = new Vector3(
            rosGyro.x + gyroBiasDeg.x * Mathf.Deg2Rad + SampleGaussian(0f, gyroStdRad),
            rosGyro.y + gyroBiasDeg.y * Mathf.Deg2Rad + SampleGaussian(0f, gyroStdRad),
            rosGyro.z + gyroBiasDeg.z * Mathf.Deg2Rad + SampleGaussian(0f, gyroStdRad)
        );
    }

}