using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Rosgraph;
using RosMessageTypes.BuiltinInterfaces;
public class ClockPublisher : MonoBehaviour
{

    private ROSConnection ros;
    
    void Start()
    {
        Application.runInBackground = true;
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<ClockMsg>("/clock");
    }

    void FixedUpdate()
    {
        double time = Time.fixedTimeAsDouble;
        int sec = (int)time;
        uint nanosec = (uint)((time - sec) * 1e9);

        ClockMsg clockMsg = new ClockMsg
        {
            clock = new TimeMsg(sec, nanosec)
        };

        ros.Publish("/clock", clockMsg);
    }
}
