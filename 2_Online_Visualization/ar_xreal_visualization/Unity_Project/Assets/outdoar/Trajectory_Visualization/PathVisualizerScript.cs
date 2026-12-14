using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class PathVisualizerScript : MonoBehaviour
{
    // --------------------------------------------------
    // E2E LATENCY
    // --------------------------------------------------

    private ROSConnection ros;
    private int pendingAckFrameId = -1;

    // --------------------------------------------------
    // UDP
    // --------------------------------------------------

    [Header("UDP-Receiver Path Visualization")]
    [SerializeField]
    private int trajectoryUdpPort = 50011;
    private UdpClient trajectoryUdpClient;
    private Thread trajectoryUdpThread;
    private volatile bool udpRunning;
    private string latestJson;
    private bool hasNewJson;
    private readonly object jsonLock = new object();

    // --------------------------------------------------
    // PERFORMANCE
    // --------------------------------------------------

    [Header("Performance")]
    [Min(1)]
    [SerializeField]
    private int maxCandidateLines;
    private readonly List<LineRenderer> linePool = new List<LineRenderer>();
    private int activeLineCount;

    [Min(1)]
    [SerializeField]
    private int maxGoalPoints;
    private readonly List<GameObject> goalPool = new List<GameObject>();
    private int activeGoalCount;

    // --------------------------------------------------
    // PATH SETTINGS
    // --------------------------------------------------

    [Header("Path Settings")]

    [SerializeField]
    private Material bestPathMaterial;

    [Min(0.001f)]
    [SerializeField]
    private float bestLineWidth;

    [SerializeField]
    private Material activePathMaterial;

    [Min(0.001f)]
    [SerializeField]
    private float activeLineWidth;

    [SerializeField]
    private Material validPathMaterial;

    [Min(0.001f)]
    [SerializeField]
    private float validLineWidth;


    // --------------------------------------------------
    // GOAL SETTINGS
    // --------------------------------------------------

    [Header("Goal Settings")]

    [Min(0.001f)]
    [SerializeField]
    private float bestGoalScale;

    [Min(0.001f)]
    [SerializeField]
    private float activeGoalScale;

    [Min(0.001f)]
    [SerializeField]
    private float validGoalScale;


    // --------------------------------------------------
    //  UNITY START() and UPDATE()
    // --------------------------------------------------

    /** 
        This method starts the UDP Receiver and 
        creates the visualization pools
    */
    private void Start()
    {

        // e2e latency ACK
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>("/visualization_ack");

        // 1. creates udp thread to receive grid cells
        StartUdpReceiver();

        // 2. creates pool of lines
        CreateLinePool();

        // 3. creates pool of goals
        CreateGoalPool();

    }

     /**
        Processes the latest received UDP message, converts the JSON
        data into grid cells and updates the trajectory visualization.
    */
    private void Update()
    {
        string jsonToRender;

        lock (jsonLock)
        {
            if (!hasNewJson)
            {
                return;
            }

            // take latest path
            jsonToRender = latestJson;

            // reset
            latestJson = null;
            hasNewJson = false;
        }

        if ( string.IsNullOrEmpty(jsonToRender))
        {
            return;
        }


        try
        {
            PathMessage message = JsonUtility.FromJson<PathMessage>(jsonToRender);
            Candidate[] candidates = message?.GetCandidates();

            DrawCandidates(candidates);

            // Visualization for this frame has now been updated, for e2e latency
            pendingAckFrameId = message.GetFrameId();
        }
        catch (Exception exception)
        {
            Debug.LogError($"Trajectory UDP JSON error: {exception}");
        }
    }

    // only used for e2e latency measure
    private void LateUpdate()
    {
        if (pendingAckFrameId < 0)
        {
            return;
        }

        StringMsg ackMessage = new StringMsg(pendingAckFrameId.ToString());
        ros.Publish("/visualization_ack", ackMessage);

        pendingAckFrameId = -1;
    }


    // --------------------------------------------------
    // UDP Receiver
    // --------------------------------------------------

    /**
        Creates the UDP client and starts a background thread
        for receiving trajectory visualization messages.
    */
    private void StartUdpReceiver()
    {
        try
        {
            trajectoryUdpClient = new UdpClient(trajectoryUdpPort);
            udpRunning = true;


            trajectoryUdpThread = new Thread(UdpReceiveLoop)
                {
                    IsBackground = true,
                    Name = "Trajectory UDP Receiver"
                };


            trajectoryUdpThread.Start();


            Debug.Log($"Trajectory UDP receiver started on port {trajectoryUdpPort}.");
        }
        catch (Exception exception)
        {
            Debug.LogError($"Could not start Trajectory UDP receiver: {exception}");
        }
    }

    /**
        Continuously receives path visualization messages via UDP
        and stores only the latest received message for processing
        on the Unity main thread.
    */
    private void UdpReceiveLoop()
    {
        IPEndPoint sender = new IPEndPoint(IPAddress.Any, 0);


        while (udpRunning)
        {
            try
            {
                byte[] data = trajectoryUdpClient.Receive(ref sender);

                // udp packet with no grid cells
                if (data == null || data.Length == 0)
                {
                    continue;
                }


                string json = Encoding.UTF8.GetString(data);

                // save latest paths
                lock (jsonLock)
                {
                    latestJson = json;
                    hasNewJson = true;
                }
            }
            catch (Exception exception)
            {
                if (udpRunning)
                {
                    Debug.LogError($"Trajectory UDP receive error: {exception}");
                }
            }
        }
    }



    // --------------------------------------------------
    // LINE AND GOAL POOL
    // --------------------------------------------------

    /**
        Creates a reusable pool of LineRenderer objects for trajectory visualization.
        The objects are attached to the world anchor and initially disabled.
    */
    private void CreateLinePool()
    {
        for (int i = 0; i < maxCandidateLines; i++)
        {
            GameObject lineObject = new GameObject($"candidate_path_line_{i}");
            lineObject.transform.SetParent(transform, false);


            LineRenderer lineRenderer = lineObject.AddComponent<LineRenderer>();


            lineRenderer.useWorldSpace = false;
            lineRenderer.positionCount = 0;

            lineRenderer.alignment = LineAlignment.View;
            lineRenderer.startWidth = validLineWidth;
            lineRenderer.endWidth = validLineWidth;
            lineRenderer.sharedMaterial = validPathMaterial;


            lineRenderer.numCapVertices = 4;
            lineRenderer.numCornerVertices = 4;


            lineRenderer.gameObject.SetActive(false);
            linePool.Add(lineRenderer);
        }
    }

    /**
        Creates a reusable pool of sphere objects for visualizing trajectory goals.
        The objects are attached to the world anchor and initially disabled.
    */
    private void CreateGoalPool()
    {
        for (int i = 0; i < maxGoalPoints; i++)
        {
            GameObject sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            sphere.name = $"path_goal_{i}";

            Collider collider = sphere.GetComponent<Collider>();
            if (collider != null)
            {
                Destroy(collider);
            }

            sphere.transform.SetParent(transform, false);
            sphere.transform.localScale = Vector3.one * validGoalScale;

            sphere.SetActive(false);
            goalPool.Add(sphere);
        }
    }


    // --------------------------------------------------
    // DRAW CANDIDATES
    // --------------------------------------------------

    /**
        Visualizes all received trajectory candidates.
        Valid candidates are drawn first, followed by the active candidate
        and finally the best candidate according to their visualization priority.
    */
    private void DrawCandidates(Candidate[] candidates)
    {
        activeLineCount = 0;
        activeGoalCount = 0;

        if (candidates == null || candidates.Length == 0)
        {
            DisableUnusedLines();
            DisableUnusedGoals();
            return;
        }

        Candidate activeCandidate = null;
        Candidate bestCandidate = null;



        // find active and best path
        for (int i = 0; i < candidates.Length; i++)
        {
            Candidate candidate = candidates[i];

            if (candidate == null)
            {
                continue;
            }

            if (candidate.IsActive())
            {
                activeCandidate = candidate;
            }

            if (candidate.IsBest())
            {
                bestCandidate = candidate;
            }
        }


        // 1. draw valid paths 
        for (int i = 0; i < candidates.Length; i++)
        {
            Candidate candidate = candidates[i];

            if (candidate == null)
            {
                continue;
            }

            if (candidate.IsActive() || candidate.IsBest())
            {
                continue;
            }

            DrawCandidateWithoutOverlap(candidate, validPathMaterial, validLineWidth, 0, activeCandidate, bestCandidate);
            DrawGoalSphere(candidate, validPathMaterial, validGoalScale);
        }


        // 2. draw best path
        if (bestCandidate != null)
        {
            DrawCandidateWithoutOverlap(bestCandidate, bestPathMaterial, bestLineWidth, 1, activeCandidate);
            
            // do not draw active when best = active path
            if (activeCandidate != bestCandidate)
            {
                DrawGoalSphere(bestCandidate, bestPathMaterial, bestGoalScale);
            }
        }

   
        // 3. draw active path, highest priority always drawn
        if (activeCandidate != null)
        {
            DrawFullCandidatePath(activeCandidate, activePathMaterial, activeLineWidth, 2);
            DrawGoalSphere(activeCandidate, activePathMaterial, activeGoalScale);
        }

        DisableUnusedLines();
        DisableUnusedGoals();
    }


    /**
        Draws the visible parts of a trajectory candidate while removing segments
        that overlap with higher-priority candidates.
    */
    private void DrawCandidateWithoutOverlap(Candidate candidate, Material material, float width, int sortingOrder, params Candidate[] higherPriorityCandidates)
    {
        if (candidate == null)
        {
            return;
        }

        PointData[] path = candidate.GetPath();

        if (path == null || path.Length < 2)
        {
            return;
        }

        List<Vector3> visibleRun = new List<Vector3>();

        for (int i = 0; i < path.Length - 1; i++)
        {
            PointData pointA = path[i];
            PointData pointB = path[i + 1];

            if (pointA == null || pointB == null)
            {
                FlushLineRun(visibleRun, material, width, sortingOrder);
                visibleRun.Clear();

                continue;
            }

            Vector3 start = RosPositionToUnity(pointA);
            Vector3 end = RosPositionToUnity(pointB);

            bool covered =  false;

            for (int j = 0; j < higherPriorityCandidates.Length; j++)
            {
                Candidate higherPriority = higherPriorityCandidates[j];

                if (IsSegmentCoveredByCandidate(pointA, pointB, higherPriority))
                {
                    covered = true;
                    break;
                }
            }

            // draw what already not covered
            if (covered)
            {
                FlushLineRun(visibleRun, material, width, sortingOrder);
                visibleRun.Clear();

                continue;
            }
            
            // only for the first pair start end points
            if (visibleRun.Count == 0)
            {
                visibleRun.Add(start);
            }

            visibleRun.Add(end);
        }

        // rest is not already covered by higher priority, draw it
        FlushLineRun(visibleRun, material, width, sortingOrder);
    }


    private void DrawFullCandidatePath(Candidate candidate, Material material, float width, int sortingOrder)
    {
        if (candidate == null)
        {
            return;
        }

        PointData[] path = candidate.GetPath();

        if (path == null || path.Length < 2)
        {
            return;
        }

        List<Vector3> currentRun = new List<Vector3>();

        for (int i = 0; i < path.Length; i++)
        {
            Vector3 position = RosPositionToUnity(path[i]);
            currentRun.Add(position);
        }

        FlushLineRun(currentRun, material, width, sortingOrder);
    }


    // --------------------------------------------------
    // FLUSH LINE RUN
    // --------------------------------------------------

    private void FlushLineRun(List<Vector3> positions, Material material, float width, int sortingOrder)
    {
        if (positions == null || positions.Count < 2)
        {
            return;
        }


        LineRenderer lineRenderer = GetLineFromPool();
        if (lineRenderer == null)
        {
            return;
        }


        lineRenderer.positionCount = positions.Count;
        lineRenderer.sharedMaterial = material;
        lineRenderer.startWidth = width;
        lineRenderer.endWidth = width;
        lineRenderer.sortingOrder = sortingOrder;


        for (int i = 0; i < positions.Count; i++)
        {
            lineRenderer.SetPosition(i, positions[i]);
        }
        lineRenderer.gameObject.SetActive(true);
    }


    // --------------------------------------------------
    // CHECK SEGMENT COVERAGE
    // --------------------------------------------------

    private bool IsSegmentCoveredByCandidate(PointData segmentStart, PointData segmentEnd, Candidate candidate)
    {
        if (candidate == null)
        {
            return false;
        }

        PointData[] path = candidate.GetPath();

        if (path == null || path.Length < 2)
        {
            return false;
        }

        for (int i = 0; i < path.Length - 1; i++)
        {
            PointData otherStart = path[i];
            PointData otherEnd = path[i + 1];

            if (otherStart == null || otherEnd == null)
            {
                continue;
            }

            if ( segmentStart.GetIndex() == otherStart.GetIndex() && segmentEnd.GetIndex() == otherEnd.GetIndex())
            {
                return true;
            }
        }

        return false;
    }

    // --------------------------------------------------
    // DRAW GOAL SPHERE
    // --------------------------------------------------

    private void DrawGoalSphere(Candidate candidate, Material material, float scale)
    {
        if (candidate == null)
        {
            return;
        }

        PointData[] path = candidate.GetPath();

        if (path == null || path.Length == 0)
        {
            return;
        }

        PointData goalPoint = path[path.Length - 1];

        if (goalPoint == null)
        {
            return;
        }

        GameObject sphere = GetGoalFromPool();

        if (sphere == null)
        {
            return;
        }

        sphere.transform.localPosition = RosPositionToUnity(goalPoint);
        sphere.transform.localScale = Vector3.one* scale;

        Renderer renderer = sphere.GetComponent<Renderer>();
        renderer.sharedMaterial = material;
        

        sphere.SetActive(true);
    }


    // --------------------------------------------------
    // ROS -> UNITY Mapping
    // --------------------------------------------------

    /**
        Converts a position from the gravity-aligned FastLIO coordinate system
        to the Unity coordinate system.

        Mapping:
            Unity X = -ROS Y
            Unity Y =  ROS Z
            Unity Z =  ROS X
    */
    private Vector3 RosPositionToUnity(PointData point)
    {
        /*
        * ROS:
        * x = forward
        * y = left
        * z = up
        *
        * Unity:
        * x = right
        * y = up
        * z = forward
        */

        return new Vector3(-point.GetYPose(), point.GetZPose(), point.GetXPose());
    }


    // --------------------------------------------------
    // GET LINE / GOAL
    // --------------------------------------------------

    /**
        Returns the next available LineRenderer from the pool.
        activeLineCount represents the index of the next free line
        for the current visualization update.
    */
    private LineRenderer GetLineFromPool()
    {
        if (activeLineCount >= linePool.Count)
        {
            Debug.LogWarning( "Line pool exhausted.");
            return null;
        }


        LineRenderer lineRenderer = linePool[activeLineCount];
        activeLineCount++;


        lineRenderer.gameObject.SetActive(false);
        lineRenderer.positionCount =0;


        return lineRenderer;
    }



    /**
        Returns the next available goal sphere from the pool.
        activeGoalCount represents the index of the next free goal sphere
        for the current visualization update.
    */
    private GameObject GetGoalFromPool()
    {
        if (activeGoalCount >= goalPool.Count)
        {
            Debug.LogWarning( "Goal pool exhausted.");
            return null;
        }


        GameObject sphere = goalPool[activeGoalCount];
        activeGoalCount++;


        return sphere;
    }


    // --------------------------------------------------
    // DISABLE UNUSED LINES AND GOALS
    // --------------------------------------------------

    /**
        Disables all LineRenderer objects that were not used
        during the current visualization update.
    */
    private void DisableUnusedLines()
    {
        for (int i = activeLineCount; i < linePool.Count; i++)
        {
            LineRenderer lineRenderer = linePool[i];

            if (lineRenderer == null)
            {
                continue;
            }


            lineRenderer.positionCount = 0;
            lineRenderer.gameObject.SetActive(false);
        }
    }

    /**
        Disables all goal spheres that were not used
        during the current visualization update.
    */
    private void DisableUnusedGoals()
    {
        for (int i = activeGoalCount; i < goalPool.Count; i++)
        {
            GameObject goal = goalPool[i];

            if (goal == null)
            {
                continue;
            }


            goal.SetActive(false);
        }
    }



    // --------------------------------------------------
    // CLEAR VISUALIZATION
    // --------------------------------------------------
    /**
        Clears the current trajectory visualization and resets the pool indices.
        Resetting the counters makes all pooled lines and goal spheres
        available again for the next visualization update.
    */
    public void ClearVisualization()
    {
        pendingAckFrameId = -1;

        activeLineCount = 0;
        activeGoalCount = 0;

        DisableUnusedLines();
        DisableUnusedGoals();


        lock (jsonLock)
        {
            latestJson = null;
            hasNewJson = false;
        }
    }


    // --------------------------------------------------
    // DISABLE
    // --------------------------------------------------

    private void OnDisable()
    {
        ClearVisualization();
    }


    // --------------------------------------------------
    // DESTROY
    // --------------------------------------------------

    private void OnDestroy()
    {
        udpRunning = false;


        if (trajectoryUdpClient != null)
        {
            trajectoryUdpClient.Close();
            trajectoryUdpClient = null;
        }


        if (trajectoryUdpThread != null && trajectoryUdpThread.IsAlive)
        {
            trajectoryUdpThread.Join(500);
        }


        trajectoryUdpThread = null;


        ClearVisualization();
    }
}