using UnityEngine;
using System;
using RosMessageTypes.Std;
using RosMessageTypes.Nav;
using RosMessageTypes.Geometry;

public class WheelEncoders : Ros2SensorBase
{
    [Header("Timing (Hz)")]
    public float publishRate = 50f;
    protected override float PublishRateHz => publishRate; 

    [Header("Frame")]
    public string frameId = "odom";

    [Header("Wheel Colliders")]
    public WheelCollider wheelFL;
    public WheelCollider wheelFR;
    public WheelCollider wheelRL;
    public WheelCollider wheelRR;

    [Header("ROS Topic")]
    public string topic = "/wheelENC/data";

    [Header("Noise (optional, set to 0 for ideal)")]
    public float linearVelNoiseStd = 0.01f;
    public float angularVelNoiseStd = 0.01f;

    private OdometryMsg msg;
    private float wheelRadius;
    private float wheelbase;
    private double posX = 0.0;
    private double posY = 0.0;
    private double yaw = 0.0;
    private double linearVelX = 0.0;
    private double angularVelZ = 0.0;

    protected override void Start()
    {

        if (!wheelFL || !wheelFR || !wheelRL || !wheelRR)
        {
            Debug.LogError("[WheelENC] Missing wheel encoders, not assigned or found in parent.");
            enabled = false;
            return;
        }

        // Auto-measure car geometry from the colliders
        wheelRadius = wheelRL.radius * wheelRL.transform.lossyScale.y;
        Vector3 frontAxle = (wheelFL.transform.position + wheelFR.transform.position) * 0.5f;
        Vector3 rearAxle  = (wheelRL.transform.position + wheelRR.transform.position) * 0.5f;
        wheelbase = Vector3.Distance(frontAxle, rearAxle);

        Debug.Log($"[WheelENC] wheelRadius={wheelRadius:F4} m, wheelbase={wheelbase:F4} m");
        base.Start();

        msg = new OdometryMsg
        {
            header = new HeaderMsg {frame_id = frameId},
            child_frame_id = "base_link",
            pose = new PoseWithCovarianceMsg
            {
                pose = new PoseMsg(
                    new PointMsg(0, 0, 0),
                    new QuaternionMsg(0, 0, 0, 1)
                ),
                covariance = new double[36]
            },
            twist = new TwistWithCovarianceMsg
            {
                twist = new TwistMsg(
                    new Vector3Msg(0, 0, 0),
                    new Vector3Msg(0, 0, 0)
                ),
                covariance = new double[36]
            }
        };

        // Non-zero diagonal covariances so ROS 2 / RTABMap accept the odometry cleanly
        msg.pose.covariance[0]  = 0.01; // x
        msg.pose.covariance[7]  = 0.01; // y
        msg.pose.covariance[35] = 0.02; // yaw
        msg.twist.covariance[0]  = 0.01; // vx
        msg.twist.covariance[35] = 0.02; // wz
    }

    protected override void RegisterPublishers()
    {
        ros.RegisterPublisher<OdometryMsg>(topic);
    }

    protected override void FixedUpdate()
    {
        float dt = Time.fixedDeltaTime;

        // Forward speed from rear wheel RPMs (RPM -> rad/s -> m/s)
        float avgRearRpm = (wheelRL.rpm + wheelRR.rpm) * 0.5f;
        double rawVx = avgRearRpm * (2.0 * Math.PI / 60.0) * wheelRadius;

        // Steering angle: flip sign for Unity (+right) -> ROS (+left)
        float avgSteerDeg = (wheelFL.steerAngle + wheelFR.steerAngle) * 0.5f;
        double steerRad = -avgSteerDeg * Mathf.Deg2Rad;

        // Turning rate (rad/s)
        double rawWz = (wheelbase > 1e-4f) ? (rawVx / wheelbase) * Math.Tan(steerRad) : 0.0;

        // Only add noise while moving so the parked car doesn't drift
        bool isMoving = Math.Abs(rawVx) > 1e-3;
        linearVelX  = isMoving ? rawVx + SampleGaussian(0f, linearVelNoiseStd) : 0.0;
        angularVelZ = isMoving ? rawWz + SampleGaussian(0f, angularVelNoiseStd) : 0.0;

        // Integrate position and heading every physics step
        double dYaw   = angularVelZ * dt;
        double midYaw = yaw + dYaw * 0.5;
        posX += linearVelX * Math.Cos(midYaw) * dt;
        posY += linearVelX * Math.Sin(midYaw) * dt;
        yaw  += dYaw;

        base.FixedUpdate();
    }

    protected override void Publish()
    {
        msg.header.stamp = GetCurrentRosTime();

        msg.pose.pose.position.x    = posX;
        msg.pose.pose.position.y    = posY;
        msg.pose.pose.orientation.z = Math.Sin(yaw * 0.5);
        msg.pose.pose.orientation.w = Math.Cos(yaw * 0.5);

        msg.twist.twist.linear.x  = linearVelX;
        msg.twist.twist.angular.z = angularVelZ;

        ros.Publish(topic, msg);
    }
}
