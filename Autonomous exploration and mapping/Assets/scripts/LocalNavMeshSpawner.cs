using System.Collections.Generic;
using UnityEngine;
using UnityEngine.AI;

public class LocalNavMeshSpawner : MonoBehaviour
{
    [Header("Spawn Safety")]
    [Tooltip("Minimum distance from any NavMesh edge when spawning the car or target.")]
    public float minSpawnWallClearance = 0.45f;
    public int maxSpawnAttempts = 40;

    [Header("Path Centering & Resampling")]
    [Tooltip("Match this to ROS 2 waypoint spacing.")]
    public float waypointSpacing = 0.25f;
    [Tooltip("Target clearance from walls; narrow hallways settle naturally in the middle.")]
    public float desiredWallClearance = 1.0f;
    public int centeringIterations = 15;

    private struct NavTriangle
    {
        public Vector3 v1, v2, v3;
    }

    private readonly List<NavTriangle> navTriangles = new List<NavTriangle>();
    private readonly List<float> cumulativeAreas = new List<float>();
    private float totalArea = 0f;

    void Awake()
    {
        BuildNavMeshIndex();
    }

    private void BuildNavMeshIndex()
    {
        navTriangles.Clear();
        cumulativeAreas.Clear();
        totalArea = 0f;

        NavMeshTriangulation data = NavMesh.CalculateTriangulation();
        int totalTriangles = data.indices.Length / 3;

        for (int i = 0; i < totalTriangles; i++)
        {
            Vector3 v1 = data.vertices[data.indices[i * 3]];
            Vector3 v2 = data.vertices[data.indices[i * 3 + 1]];
            Vector3 v3 = data.vertices[data.indices[i * 3 + 2]];

            float area = 0.5f * Vector3.Cross(v2 - v1, v3 - v1).magnitude;
            if (area < 1e-4f) continue;

            navTriangles.Add(new NavTriangle { v1 = v1, v2 = v2, v3 = v3 });
            totalArea += area;
            cumulativeAreas.Add(totalArea);
        }

        if (navTriangles.Count == 0)
        {
            Debug.LogError($"No NavMesh found in scene for {gameObject.name}! Check your NavMesh bake.");
        }
    }

    public Vector3 GetRandomSafePoint()
    {
        if (navTriangles.Count == 0) return transform.position;

        Vector3 bestFallback = SampleAreaWeightedPoint();
        float bestClearance = -1f;

        for (int attempt = 0; attempt < maxSpawnAttempts; attempt++)
        {
            Vector3 candidate = SampleAreaWeightedPoint();

            if (NavMesh.FindClosestEdge(candidate, out NavMeshHit edge, NavMesh.AllAreas))
            {
                if (edge.distance >= minSpawnWallClearance)
                    return candidate;

                if (edge.distance > bestClearance)
                {
                    bestClearance = edge.distance;
                    bestFallback = candidate;
                }
            }
        }

        return bestFallback;
    }

    public bool TrySampleSpawnAndPath(
        float minPathLength,
        float maxPathLength,
        out Vector3 spawnPos,
        out Vector3 targetPos,
        out List<Vector3> centeredPath,
        int maxPairAttempts = 25)
    {
        spawnPos = GetRandomSafePoint();
        targetPos = spawnPos;
        centeredPath = null;

        NavMeshPath navPath = new NavMeshPath();

        for (int i = 0; i < maxPairAttempts; i++)
        {
            Vector3 candidateStart = (i == 0) ? spawnPos : GetRandomSafePoint();
            Vector3 candidateTarget = GetRandomSafePoint();

            if (!NavMesh.CalculatePath(candidateStart, candidateTarget, NavMesh.AllAreas, navPath) ||
                navPath.status != NavMeshPathStatus.PathComplete ||
                navPath.corners.Length < 2)
            {
                continue;
            }

            float rawLength = ComputePolylineLength(navPath.corners);
            if (rawLength < minPathLength || rawLength > maxPathLength)
                continue;

            centeredPath = BuildCenteredPath(navPath.corners);
            if (centeredPath.Count < 3)
                continue;

            spawnPos = centeredPath[0];
            targetPos = centeredPath[centeredPath.Count - 1];
            return true;
        }

        return false;
    }

    public bool TryBuildCenteredPath(Vector3 start, Vector3 end, out List<Vector3> centeredPath)
    {
        centeredPath = null;
        NavMeshPath navPath = new NavMeshPath();

        if (!NavMesh.CalculatePath(start, end, NavMesh.AllAreas, navPath) ||
            navPath.status != NavMeshPathStatus.PathComplete ||
            navPath.corners.Length < 2)
        {
            return false;
        }

        centeredPath = BuildCenteredPath(navPath.corners);
        return centeredPath.Count >= 2;
    }

    public List<Vector3> BuildCenteredPath(Vector3[] rawCorners)
    {
        float spacing = Mathf.Max(0.05f, waypointSpacing);
        List<Vector3> pts = ResamplePolyline(rawCorners, spacing);
        if (pts.Count < 3) return pts;

        float maxProbe = Mathf.Max(0.2f, desiredWallClearance);
        var nextPts = new List<Vector3>(pts);

        for (int iter = 0; iter < centeringIterations; iter++)
        {
            // Light smoothing pass (skipped if it would cross a wall)
            for (int i = 1; i < pts.Count - 1; i++)
            {
                Vector3 avg = 0.5f * (pts[i - 1] + pts[i + 1]);
                Vector3 smoothed = Vector3.Lerp(pts[i], avg, 0.35f);

                if (!NavMesh.Raycast(pts[i], smoothed, out _, NavMesh.AllAreas) &&
                    NavMesh.SamplePosition(smoothed, out NavMeshHit valid, 0.3f, NavMesh.AllAreas))
                {
                    nextPts[i] = valid.position;
                }
                else
                {
                    nextPts[i] = pts[i];
                }
            }

            // Push each interior point toward the midpoint between the left and right walls
            for (int i = 1; i < nextPts.Count - 1; i++)
            {
                Vector3 tangent = nextPts[i + 1] - nextPts[i - 1];
                tangent.y = 0f;
                if (tangent.sqrMagnitude < 1e-6f) continue;
                tangent.Normalize();

                Vector3 left = new Vector3(-tangent.z, 0f, tangent.x);
                Vector3 right = -left;

                float dLeft = ProbeClearance(nextPts[i], left, maxProbe);
                float dRight = ProbeClearance(nextPts[i], right, maxProbe);

                float shift = 0.5f * (dLeft - dRight);
                if (Mathf.Abs(shift) < 0.01f) continue;

                Vector3 candidate = nextPts[i] + left * shift;
                if (NavMesh.SamplePosition(candidate, out NavMeshHit valid, 0.3f, NavMesh.AllAreas))
                {
                    nextPts[i] = valid.position;
                }
            }

            for (int i = 1; i < pts.Count - 1; i++)
                pts[i] = nextPts[i];
        }

        return ResamplePolyline(pts.ToArray(), spacing);
    }

    private static float ProbeClearance(Vector3 origin, Vector3 dir, float maxDist)
    {
        Vector3 target = origin + dir * maxDist;
        if (NavMesh.Raycast(origin, target, out NavMeshHit hit, NavMesh.AllAreas))
            return Vector3.Distance(origin, hit.position);
        return maxDist;
    }

    private Vector3 SampleAreaWeightedPoint()
    {
        float r = Random.value * totalArea;
        int triIdx = cumulativeAreas.BinarySearch(r);
        if (triIdx < 0) triIdx = ~triIdx;
        triIdx = Mathf.Clamp(triIdx, 0, navTriangles.Count - 1);

        NavTriangle tri = navTriangles[triIdx];
        float r1 = Random.value;
        float r2 = Random.value;
        if (r1 + r2 > 1f)
        {
            r1 = 1f - r1;
            r2 = 1f - r2;
        }

        return tri.v1 + r1 * (tri.v2 - tri.v1) + r2 * (tri.v3 - tri.v1);
    }

    private static List<Vector3> ResamplePolyline(Vector3[] corners, float spacing)
    {
        var result = new List<Vector3>();
        if (corners == null || corners.Length == 0) return result;

        result.Add(corners[0]);
        float carry = 0f;

        for (int i = 1; i < corners.Length; i++)
        {
            Vector3 a = corners[i - 1];
            Vector3 b = corners[i];
            float segLen = Vector3.Distance(a, b);
            if (segLen < 1e-4f) continue;

            float d = spacing - carry;
            while (d <= segLen)
            {
                result.Add(Vector3.Lerp(a, b, d / segLen));
                d += spacing;
            }
            carry = segLen - (d - spacing);
        }

        if (Vector3.Distance(result[result.Count - 1], corners[corners.Length - 1]) > 0.05f)
            result.Add(corners[corners.Length - 1]);

        return result;
    }

    private static float ComputePolylineLength(Vector3[] corners)
    {
        float len = 0f;
        for (int i = 1; i < corners.Length; i++)
            len += Vector3.Distance(corners[i - 1], corners[i]);
        return len;
    }
}