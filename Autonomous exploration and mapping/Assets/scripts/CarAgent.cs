using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.AI;
using UnityEngine.UIElements;
using UnityEditor;
using System.Collections.Generic;

public class CarAgent : Agent
{
    [Header("Hardware Link")]
    public Chassis chassis;

    [Header("Target Object")]
    public Transform Target;
    public MeshRenderer meshRenderer;

    [Header("Navmesh Target Spawner")]
    public LocalNavMeshSpawner spawner;
    [Header("Collision & Recovery")]
    public float maxStuckDuration = 2.5f;
    private float m_StuckTimer = 0f;
    private bool m_IsColliding = false;

    [Header("Heuristic Smoothing (Keyboard Only)")]
    public float steeringSensitivity = 3f;
    public float speedSensitivity = 0.25f;
    public float turretSensitivity = 4f;

    [HideInInspector]
    public bool hadCollisionThisStep = false;
    private float curriculumProgress = 0f;
    private float spawnRadius = 10f;
    private float maxSpawnAngle = 45;
    private float m_AiSteering = 0f;
    private float m_PrevSteering = 0f;
    private float m_PDcontrollerMotor = 0f;
    private List<Vector3> m_CenteredPath = new List<Vector3>();
    private float m_PathUpdateTimer = 0f;

    [Header("Training mode")]
    public bool trainingMode = true;
    public float startingStepOffset = 0f;
    public override void OnEpisodeBegin()
    {
        m_StuckTimer = 0f;
        m_IsColliding = false;
        m_PrevSteering = 0f;
        
        if (trainingMode) {
            //curriculumProgress = Mathf.Clamp01((Academy.Instance.TotalStepCount * 5 + startingStepOffset)/ 2e6f);
            curriculumProgress = 1.0f;
            if (chassis != null)
            {
                chassis.SetNeutral();

                if (chassis.carRigidbody != null)
                {
                    chassis.carRigidbody.linearVelocity = Vector3.zero;
                    chassis.carRigidbody.angularVelocity = Vector3.zero;
                }
            }

            float minPathLen = 2.0f;
            float maxPathLen = Mathf.Lerp(4.0f, 25.0f, curriculumProgress);

            if (spawner.TrySampleSpawnAndPath(
                    minPathLen,
                    maxPathLen,
                    out Vector3 spawnPos,
                    out Vector3 targetPos,
                    out List<Vector3> centeredPath))
            {
                // Face along the start of the path with a small random yaw error
                Vector3 startDir = centeredPath[1] - centeredPath[0];
                startDir.y = 0f;
                Quaternion baseRot = startDir.sqrMagnitude > 1e-4f
                    ? Quaternion.LookRotation(startDir.normalized)
                    : Quaternion.Euler(0f, Random.Range(0f, 360f), 0f);

                Quaternion spawnRot = baseRot * Quaternion.Euler(0f, Random.Range(-25f, 25f), 0f);

                transform.SetPositionAndRotation(spawnPos + new Vector3(0f, 0.1f, 0f), spawnRot);
                Target.position = targetPos + new Vector3(0f, 0.05f, 0f);

                m_CenteredPath = centeredPath;
                m_PathUpdateTimer = 0.5f;
            }
            else
            {
                Vector3 fallbackCar = spawner.GetRandomSafePoint();
                Vector3 fallbackTarget = spawner.GetRandomSafePoint();
                transform.SetPositionAndRotation(
                    fallbackCar + new Vector3(0f, 0.1f, 0f),
                    Quaternion.Euler(0f, Random.Range(0f, 360f), 0f)
                );
                Target.position = fallbackTarget + new Vector3(0f, 0.05f, 0f);
                m_CenteredPath.Clear();
                m_PathUpdateTimer = 0f;
            }
        }
    }    

    public override void CollectObservations(VectorSensor sensor)
    {
        if (chassis == null) return;
        float[] telemetryData = chassis.GetTelemetryState();

        sensor.AddObservation(telemetryData);
        
        float maxArenaSize = 20f;

        Vector3 relativeTargetPos = transform.InverseTransformPoint(Target.position);
        sensor.AddObservation(relativeTargetPos.x / maxArenaSize);
        sensor.AddObservation(relativeTargetPos.z / maxArenaSize);
    }       
    
    
    // Rewards

    private void OnCollisionEnter(Collision collision)
    {
        if (trainingMode && collision.gameObject.CompareTag("object")) 
        {
            m_IsColliding = true;
            AddReward(-1.0f); // Initial bump penalty; episode does not terminate
        }
    }

    private void OnCollisionStay(Collision collision)
    {
        if (trainingMode && collision.gameObject.CompareTag("object"))
        {
            m_IsColliding = true;
            AddReward(-0.001f); // Minor tick penalty for lingering/pressing into wall
        }
    }

    private void OnCollisionExit(Collision collision)
    {
        if (trainingMode && collision.gameObject.CompareTag("object"))
        {
            m_IsColliding = false;
        }
    }
    public override void OnActionReceived(ActionBuffers actions)
    {
        m_AiSteering = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
 
        float currentDistance = Vector3.Distance(transform.position, Target.position);

        // kill switch if physics glitch out
        if (transform.position.y < -2f || transform.position.y > 10f || currentDistance > 60f)
        {
            SetReward(-5.0f);
            EndEpisode();
            return;
        }
        
        float dSteering = m_AiSteering - m_PrevSteering;

        // squaring the dealta punishes large sudden jumps while being forgiving for small tracking adjustments
        float actionDeltaJitter = dSteering * dSteering;

        AddReward(-0.01f * actionDeltaJitter);

        m_PrevSteering = m_AiSteering;

        // WALL RECOVERY AND STUCK TIMER #############################

        if(trainingMode && m_IsColliding)
        {
            float speed = (chassis != null && chassis.carRigidbody != null) ? chassis.carRigidbody.linearVelocity.magnitude : 0f;
            // increment the timer only if the car is immobile
            if(speed < 0.2f)
            {
                m_StuckTimer += Time.fixedDeltaTime;
            }
            // car is stuck for too long
            if (m_StuckTimer >= maxStuckDuration)
            {
                SetReward(-10.0f);
                EndEpisode();
                return;
            }
        }
        else
        {
            m_StuckTimer = Mathf.Max(0f, m_StuckTimer - Time.fixedDeltaTime * 0.2f);
        }
        // ############################


        // Reached Target (Big Reward)
        // Mathf.Lerp(A, B, t): Stands for "Linear Interpolation". It blends between value A and value B based on a percentage t.
        if (trainingMode && currentDistance < Mathf.Lerp(0.7f, 0.3f, curriculumProgress))
        {
            Vector3 directionToTarget = (Target.position - transform.position).normalized;
            float alignment = Vector3.Dot(transform.forward, directionToTarget);
            float formBonus = Mathf.Clamp01(alignment);
            float finalWinReward = 15.0f + (10.0f * formBonus);
            AddReward(finalWinReward);
            EndEpisode();
        }
        // Still playing
        else
        {
            if (!m_IsColliding)
            {
                Vector3 nextWaypoint = GetNextWaypoint();
                Vector3 directionToWaypoint = (nextWaypoint - transform.position).normalized;
                Vector3 currentVelocity = chassis.carRigidbody.linearVelocity;

                // Reward the agent for moving its velocity vector along path
                float velocityTowardsWaypoint = Vector3.Dot(currentVelocity, directionToWaypoint);
                AddReward(velocityTowardsWaypoint * 0.002f);

                // Continuous alignment bonus toward the WAYPOINT
                float alignmentToWaypoint = Vector3.Dot(transform.forward, directionToWaypoint);
                if(alignmentToWaypoint > 0f)
                {
                    AddReward(0.005f * alignmentToWaypoint);
                }
            }
            if (MaxStep != 0)
            {
                AddReward(-1.0f / MaxStep);
            }
        }

    }

    void FixedUpdate()
    {
        float finalMotor = m_PDcontrollerMotor;
        float finalSteering = m_AiSteering;

        if (chassis != null)
        {
            chassis.SetSpeed(finalMotor);
            chassis.SetSteering(finalSteering);
        }
    }

    private Vector3 GetNextWaypoint()
    {
        m_PathUpdateTimer -= Time.fixedDeltaTime;

        if ((m_PathUpdateTimer <= 0f || m_CenteredPath.Count == 0) && spawner != null)
        {
            if (spawner.TryBuildCenteredPath(transform.position, Target.position, out List<Vector3> centered))
            {
                m_CenteredPath = centered;
            }
            m_PathUpdateTimer = 0.5f;
        }

        if (m_CenteredPath.Count > 1)
        {
            // Return a lookahead point ~0.5 m ahead (2 waypoints at 0.25 m spacing)
            int nextIdx = Mathf.Min(2, m_CenteredPath.Count - 1);
            return m_CenteredPath[nextIdx];
        }

        return Target.position;
    }

    private void OnDrawGizmos()
    {
        for (int i = 0; i < m_CenteredPath.Count - 1; i++)
        {
            Handles.color = meshRenderer.material.color;
            Handles.DrawLine(m_CenteredPath[i] + Vector3.up * 0.05f, m_CenteredPath[i + 1] + Vector3.up * 0.05f, 5f);
        }
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuousActionsOut = actionsOut.ContinuousActions;
        var keyboard = Keyboard.current;
        
        if (keyboard == null) return;

        float targetSpeed = 0f;
        float targetSteering = 0f;

        if (keyboard.upArrowKey.isPressed) targetSpeed = 1f;
        if (keyboard.downArrowKey.isPressed) targetSpeed = -1f;

        if (keyboard.rightArrowKey.isPressed) targetSteering = 1f;
        if (keyboard.leftArrowKey.isPressed) targetSteering = -1f;


        // Directly assign the raw inputs to the action buffers
        continuousActionsOut[0] = targetSteering;
        m_PDcontrollerMotor = targetSpeed;
    }
}