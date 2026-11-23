using UnityEngine;

public class Chassis : MonoBehaviour
{
    [Header("Sub-Components")]
    public Motor motor;
    public Steering steering;

    [Header("Hardware References")]
    public Rigidbody carRigidbody;
    public WheelCollider frontLeftWheel, frontRightWheel, rearLeftWheel, rearRightWheel;

    [Header("Sensors")]
    public Imu imu;

    private const int YoloFeatureCount = 27;
    private readonly float[] m_Telemetry = new float[11 + YoloFeatureCount];

    void Awake() 
    {
        Initialize();
    }

    public void Initialize()
    {
        WheelCollider[] allWheels = { frontLeftWheel, frontRightWheel, rearLeftWheel, rearRightWheel };
        
        motor.Initialize(allWheels, carRigidbody);
        steering.Initialize(frontLeftWheel, frontRightWheel);
    }

    public void SetSpeed(float speed)
    {
        motor.SetSpeed(speed);
    }

    public void SetSteering(float swing)
    {
        steering.SetSteering(swing);
    }

    public void SetNeutral()
    {
        motor.StopMotor();
        steering.SetNeutralSwing();
    }

    public float[] GetTelemetryState()
    {
        Vector3 accel = imu.GetAccelerometer();
        Vector3 gyro = imu.GetGyroscope();

        float maxAccel = 16f;
        float maxGyro = 2000f;

        // hardware telemetry
        m_Telemetry[0] = motor.GetCurrentSetSpeed();
        m_Telemetry[1] = steering.GetCurrentSetSwing();
        
        m_Telemetry[4] = Mathf.Clamp(accel.x / maxAccel, -1f, 1f);
        m_Telemetry[5] = Mathf.Clamp(accel.y / maxAccel, -1f, 1f);
        m_Telemetry[6] = Mathf.Clamp(accel.z / maxAccel, -1f, 1f);
        
        m_Telemetry[7] = Mathf.Clamp(gyro.x / maxGyro, -1f, 1f);
        m_Telemetry[8] = Mathf.Clamp(gyro.y / maxGyro, -1f, 1f);
        m_Telemetry[9] = Mathf.Clamp(gyro.z / maxGyro, -1f, 1f);
       
        return m_Telemetry;
    }
}