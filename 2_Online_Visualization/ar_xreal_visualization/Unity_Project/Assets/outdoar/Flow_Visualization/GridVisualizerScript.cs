using System;
using System.Collections.Generic;
using UnityEngine;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

/**
    This class receives grid cell data via UDP and visualizes
    the cells as 3D arrows in Unity.

    For performance reasons, a fixed pool of arrow GameObjects is created
    once and reused instead of creating and destroying arrows at runtime.

    Each active grid cell is associated with an arrow and stores its last
    smoothed direction. Direction smoothing and arrow reuse are preserved
    only while the same grid cell is present in consecutive processed
    grid updates. If a cell disappears, its arrow is returned to the pool
    and its smoothing history is removed.

    Important methods:
        - UdpReceiveLoop():
            Runs in a background thread, receives grid data via UDP
            and stores only the latest received JSON message.

        - Update():
            Processes the latest stored grid message and updates
            the arrow visualization.
*/
public class GridVisualizerScript : MonoBehaviour
{

    // --------------------------------------------------
    // E2E LATENCY
    // --------------------------------------------------

    private ROSConnection ros;
    private int pendingAckFrameId = -1;
    
    // --------------------------------------------------
    // UDP 
    // --------------------------------------------------

    // udp receiver for receiving [GridDTO]
    [Header("UDP-Receiver Flow Visualization Beam Pro")]
    [SerializeField]
    private int flowUdpPort;
    private UdpClient flowUdpClient = null;
    private Thread flowUdpThread = null;
    private volatile bool udpRunning = true;
    private string latestJson = null;
    private bool hasNewJson = false;
    private readonly object jsonLock = new object();


    // --------------------------------------------------
    // ARROW SMOOTHING
    // --------------------------------------------------

    // smoothing of direction
    // without smoothing arrows jump intensely
    [Header("Direction Smoothing [Smoothed, Unsmoothed]")]
    [Tooltip(
        "0 = very smooth / slow response, " +
        "1 = no smoothing."
    )]
    [Range(0.01f, 1.0f)]
    [SerializeField]
    private float directionSmoothingFactor;


    /**
        Stores the last smoothed direction for every grid cell.

        Smoothing works only for grid cells received in a row.
        packet1: grid id 1 received: no smoothing yet possible
        packet2: grid id 1 received: smoothing with last value
        packet3: grid id 1 missing: nothing happens with grid id 1
        packet4: grid id 1 received: no smoothing yet possible, 
                 only when received again in packet5
    
        Structure:
            [cell ID, last smoothed Unity direction]
     
        Example:
     
            case 1:
                New grid cell with ID = 1 and direction (x, x, x)
                Dictionary entry: [1, (x, x, x)]
                Since this is the first observation of the cell,
                no smoothing is applied.
     
            case 2:
                Grid cell with ID = 1 is received again in a row
                with a new direction (y, y, y).
     
                The previous smoothed direction (x, x, x)
                is blended with the new direction (y, y, y),
                resulting in the new smoothed direction (z, z, z).
     
                Dictionary entry becomes:
                [1, (z, z, z)]
    */
    private readonly Dictionary<string, Vector3> smoothedDirections = new Dictionary<string, Vector3>();

    // --------------------------------------------------
    // ARROW SETTINGS
    // --------------------------------------------------

    [Header("Arrow Settings")]
    [SerializeField]
    private Material arrowMaterialShaft;

    [SerializeField]
    private Material arrowMaterialTip;

    [SerializeField]
    private Material arrowOutlineMaterial;

    [Range(1.0f, 1.2f)]
    [SerializeField]
    private float outlineScale = 1.05f;

    [SerializeField] 
    private bool showArrowOutline = true;


    // scaling is needed because mesh is created in [0,1]
    [Min(0.01f)]
    [SerializeField]
    private float arrowLength = 0.8f;

    [Min(0.01f)]
    [SerializeField]
    private float arrowWidth = 0.25f;

    [Min(0.0f)]
    [SerializeField]
    private float arrowHeightOffset;

    // holds all total arrows
    private readonly List<GameObject> allArrows = new List<GameObject>();

    // saves all the ids that are seen in the newest udp update
    private readonly HashSet<string> seenThisUpdate = new HashSet<string>();

    // Arrows that are currently assigned to grid cells.
    // This includes:
    //      - arrows reused for cells that were already active
    //      - arrows newly assigned to cells that appeared in the current update
    private readonly Dictionary<string, GameObject> activeArrows = new Dictionary<string, GameObject>();

    // freeArrows = activeArrows - seenThisUpdate
    private readonly Queue<GameObject> freeArrows = new Queue<GameObject>();


    // --------------------------------------------------
    // ARROW MESH
    // --------------------------------------------------

    [Header("3D Arrow Mesh")]
    [Range(3, 32)]
    [SerializeField]
    private int arrowSegments;

    [Range(0.1f, 0.9f)]
    [SerializeField]
    private float shaftLengthRatio;

    [Min(0.01f)]
    [SerializeField]
    private float shaftRadius;

    [Min(0.01f)]
    [SerializeField]
    private float tipRadius;

    [Header("Performance")]
    [Min(1)]
    [SerializeField]
    private int maxArrows;

    private Mesh arrowMesh;


    // --------------------------------------------------
    // UNITY START() and UPDATE()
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

        // 2. creates arrow mesh
        arrowMesh = Create3DArrowMesh();

        // 3. creates pool of arrowMesh
        CreateArrowPool(arrowMesh);

    }

    /**
        Processes the latest received UDP message, converts the JSON
        data into grid cells and updates the grid visualization.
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

            // take latest grids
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
            GridDTO gridMessage = JsonUtility.FromJson<GridDTO>(jsonToRender);
            GridCellDTO[] cells = gridMessage?.GetGridCellDTO();

            DrawGrid(gridMessage.GetGridCellDTO());

            // visualization update completed, for e2e latency
            pendingAckFrameId = gridMessage.GetFrameId();

        }
        catch (Exception exception)
        {
            Debug.LogError($"Flow UDP JSON error: {exception}");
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
    // UDP RECEIVER
    // --------------------------------------------------

    /**
        Creates the UDP client and starts a background thread
        for receiving flow visualization messages.
    */
    private void StartUdpReceiver()
    {
        try
        {
            flowUdpClient = new UdpClient(flowUdpPort);

            flowUdpThread = new Thread(UdpReceiveLoop) {
                IsBackground = true,
                Name = "Flow UDP Receiver"
            };
            flowUdpThread.Start();

            Debug.Log($"Flow UDP receiver started on {flowUdpPort}.");
        }
        catch (Exception exception)
        {
            Debug.LogError($"Could not start Flow UDP receiver: {exception}");
        }
    }

    /**
        Continuously receives grid visualization messages via UDP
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
                byte[] data = flowUdpClient.Receive(ref sender);
                
                // udp packet with no grid cells
                if (data == null || data.Length == 0)
                {
                    continue;
                }

                string json = Encoding.UTF8.GetString(data);

                // save latest grid cells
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
                    Debug.LogError($"Flow UDP receive error: {exception}");
                }
            }
        }
    }   


    // --------------------------------------------------
    // DRAW GRID
    // --------------------------------------------------

    /**
        Updates the visualization of all received grid cells.
        - draws the arrows.
        - remembers last arrows.
        - smoothes the arrow directions.
    */
    private void DrawGrid(GridCellDTO[] cells)
    {   

        if (cells == null || cells.Length == 0)
        {   
            return;
        }


        seenThisUpdate.Clear();

        for (int i = 0; i < cells.Length; i++)
        {
            GridCellDTO cell = cells[i];


            // --------------------------------------------------
        
            // position in GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM
            // correction of gravity already applied
            Vector3 rosWorldPosition = new Vector3(cell.GetXPose(), cell.GetYPose(), cell.GetZPose());
            Vector3 rosWorldDirection = new Vector3(cell.GetXDirection(), cell.GetYDirection(), cell.GetZDirection());

            /** 
                Transformation:

                GRAVITY ALIGNED FAST LIO WORLD COORDINATE SYSTEM -> GRAVITY ALIGNED UNITY WORLD COORDINATE SYSTEM
                    - Unity X = -ROS Y
                    - Unity Y =  ROS Z
                    - Unity Z =  ROS X

                ROS coordinate system:
                   - x = forward
                   - y = left
                   - z = up
             
                Unity coordinate system:
                    - x = right
                    - y = up
                    - z = forward
            */

            Vector3 anchorLocalPosition = new Vector3(-rosWorldPosition.y, rosWorldPosition.z, rosWorldPosition.x);
            Vector3 targetDirection = new Vector3(-rosWorldDirection.y, rosWorldDirection.z, rosWorldDirection.x);


            // smoothing of direction
            Vector3 smoothedDirection;

            if (smoothedDirections.TryGetValue(cell.GetId(), out Vector3 previousDirection))
            {
                // case 1: 
                // see defintion of smoothedDirection in the beginning of the code
                smoothedDirection = Vector3.Slerp(
                        previousDirection,
                        targetDirection,
                        directionSmoothingFactor
                    );

            }
            else
            {
                // case 2: 
                // see defintion of smoothedDirection in the beginning of the code
                smoothedDirection = targetDirection;
            }

    
            // Store the new smoothed value.
            // when cell.id in next packet, then smoothing starts with this value
            smoothedDirections[cell.GetId()] = smoothedDirection;

            // --------------------------------------------------
            // ARROW POSITION
            // --------------------------------------------------

            Vector3 localArrowPosition = anchorLocalPosition + Vector3.up * arrowHeightOffset;

            // --------------------------------------------------
            // GET ARROW
            // --------------------------------------------------

            // get either arrow from last update or new arrow from free pool 
            GameObject arrow = GetOrCreateArrow(cell.GetId());

            if (arrow == null)
            {
                Debug.LogWarning($"Arrow Pool is outlimited. " + $"Max {maxArrows} arrows.");
                break;
            }

            seenThisUpdate.Add(cell.GetId());
            arrow.SetActive(true);

            // --------------------------------------------------
            // SET POSITION / ORIENTATION / SCALE ARROW
            // --------------------------------------------------

            arrow.transform.localPosition = localArrowPosition;
            arrow.transform.localRotation = Quaternion.LookRotation(smoothedDirection, Vector3.up);
            arrow.transform.localScale = new Vector3(arrowWidth, arrowWidth, arrowLength);
        }

        ReleaseUnseenArrows();
    }

    /**
        Returns the arrow that is currently assigned to the specified
        cell or assigns a free arrow from the pool if necessary.
        @return the arrow assigned to the cell or null if the pool is exhausted
    */
    private GameObject GetOrCreateArrow(string id)
    {

        // return already existing arrow because of last update
        if (
            activeArrows.TryGetValue(
                id,
                out GameObject existingArrow
            )
        )
        {
            return existingArrow;
        }

        if (freeArrows.Count == 0)
        {
            return null;
        }

        // return new arrow from the free pool
        GameObject arrow = freeArrows.Dequeue();
        activeArrows[id] = arrow;

        return arrow;
    }


    /**
        Releases arrows whose grid cells were not present in the
        latest update and returns them to the arrow pool.
        arrows that need to be released = activeArrows - seenThisUpdate
    */
    private void ReleaseUnseenArrows()
    {
        List<string> idsToRelease = null;


        foreach (
            KeyValuePair<string, GameObject> entry
            in activeArrows
        )
        {   
            // stay in active pool
            if (seenThisUpdate.Contains(entry.Key))
            {
                continue;
            }

            // save tmp to remove them
            entry.Value.SetActive(false);
            freeArrows.Enqueue(entry.Value);
            smoothedDirections.Remove(entry.Key);

            if (idsToRelease == null)
            {
                idsToRelease = new List<string>();
            }
            idsToRelease.Add(entry.Key);
        }

        if (idsToRelease == null)
        {
            return;
        }

        // remove them from active pool
        for (int i = 0; i < idsToRelease.Count; i++)
        {
            activeArrows.Remove(idsToRelease[i]);
        }
    }


    // --------------------------------------------------
    // ARROW CREATION / POOL 
    // --------------------------------------------------

    /**
        Creates the shared 3D arrow mesh (shaft + tip).
        @return The generated arrow mesh.
    */
    private Mesh Create3DArrowMesh()
    {
        int segments = Mathf.Max(3, arrowSegments);

        float shaftEndZ = Mathf.Clamp(shaftLengthRatio, 0.1f, 0.9f);
        float safeShaftRadius = Mathf.Max(0.001f, shaftRadius);
        float safeTipRadius = Mathf.Max(safeShaftRadius, tipRadius);

        List<Vector3> vertices = new List<Vector3>();
        List<int> shaftTriangles = new List<int>();
        List<int> tipTriangles = new List<int>();

        // shaft bottom
        int shaftBottomRingStart = vertices.Count;
        AddRingVertices(vertices, segments, safeShaftRadius, 0f);

        // shaft top
        int shaftTopRingStart = vertices.Count;
        AddRingVertices(vertices, segments, safeShaftRadius, shaftEndZ);


        // shaft sides
        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;

            int bottomCurrent = shaftBottomRingStart + i;
            int bottomNext = shaftBottomRingStart + next;

            int topCurrent = shaftTopRingStart + i;
            int topNext = shaftTopRingStart + next;

            shaftTriangles.Add(bottomCurrent);
            shaftTriangles.Add(topCurrent);
            shaftTriangles.Add(bottomNext);
            shaftTriangles.Add(bottomNext);
            shaftTriangles.Add(topCurrent);
            shaftTriangles.Add(topNext);
        }


        // shaft bottom cap
        int shaftBottomCenterIndex = vertices.Count;
        vertices.Add(Vector3.zero);

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;

            shaftTriangles.Add(shaftBottomCenterIndex);
            shaftTriangles.Add(shaftBottomRingStart + next);
            shaftTriangles.Add(shaftBottomRingStart + i);
        }


        // shaft top cap
        int shaftTopCenterIndex = vertices.Count;
        vertices.Add(new Vector3(0f, 0f, shaftEndZ));

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;

            shaftTriangles.Add(shaftTopCenterIndex);
            shaftTriangles.Add(shaftTopRingStart + i);
            shaftTriangles.Add(shaftTopRingStart + next);
        }


        // tip base
        int tipBaseRingStart = vertices.Count;
        AddRingVertices(vertices, segments, safeTipRadius,shaftEndZ);


        // tip point
        int tipPointIndex = vertices.Count;
        vertices.Add(new Vector3(0f, 0f, 1f));


        // tip sides
        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;

            tipTriangles.Add(tipBaseRingStart + i);
            tipTriangles.Add(tipPointIndex);
            tipTriangles.Add(tipBaseRingStart + next);
        }

        // tip base cap
        int tipBaseCenterIndex = vertices.Count;
        vertices.Add(new Vector3(0f, 0f, shaftEndZ));

        for (int i = 0; i < segments; i++)
        {
            int next = (i + 1) % segments;

            tipTriangles.Add(tipBaseCenterIndex);
            tipTriangles.Add(tipBaseRingStart + next);
            tipTriangles.Add(tipBaseRingStart + i);
        }

        // create mesh
        Mesh mesh = new Mesh{name = "StaticGrid3DArrowMesh"};
        mesh.SetVertices(vertices);
        mesh.subMeshCount = 2;
        mesh.SetTriangles(shaftTriangles, 0);
        mesh.SetTriangles(tipTriangles, 1);

        mesh.RecalculateNormals();
        mesh.RecalculateTangents();
        mesh.RecalculateBounds();

        return mesh;
    }

    /**
        Creates the predefined pool of reusable arrow GameObjects
        used for visualizing grid cells.
    */
    private void CreateArrowPool(Mesh arrowMesh)
    {
        for (int i = 0; i < maxArrows; i++)
        {
            // --------------------------------------------------
            // MAIN ARROW
            // --------------------------------------------------

            GameObject arrowObject = new GameObject($"grid_arrow_{i}");
            arrowObject.transform.SetParent(transform, false);

            MeshFilter meshFilter = arrowObject.AddComponent<MeshFilter>();
            meshFilter.sharedMesh = arrowMesh;

            MeshRenderer meshRenderer = arrowObject.AddComponent<MeshRenderer>();
            meshRenderer.sharedMaterials = new[]
            {
                arrowMaterialShaft,
                arrowMaterialTip
            };

            // --------------------------------------------------
            // WHITE OUTLINE
            // --------------------------------------------------

            GameObject outlineObject = new GameObject("Outline");
            outlineObject.transform.SetParent(arrowObject.transform, false);

            outlineObject.transform.localPosition = Vector3.zero;
            outlineObject.transform.localRotation = Quaternion.identity;
            outlineObject.transform.localScale = Vector3.one * outlineScale;

            MeshFilter outlineMeshFilter = outlineObject.AddComponent<MeshFilter>();
            outlineMeshFilter.sharedMesh = arrowMesh;

            MeshRenderer outlineRenderer = outlineObject.AddComponent<MeshRenderer>();
            outlineRenderer.sharedMaterials = new[]
            {
                arrowOutlineMaterial,
                arrowOutlineMaterial
            };

            // Enable/disable outline
            outlineObject.SetActive(showArrowOutline);

            arrowObject.SetActive(false);

            allArrows.Add(arrowObject);
            freeArrows.Enqueue(arrowObject);
        }
    }

    /**
        Adds a circular ring of vertices to the specified vertex list.
        The generated ring is used for constructing the 3D arrow mesh.

        @param vertices The list to which the generated vertices are added.
        @param segments The number of vertices around the ring.
        @param radius The radius of the ring.
        @param z The position of the ring along the local Z-axis.
    */

    private static void AddRingVertices(List<Vector3> vertices, int segments, float radius, float z)
    {
        for (int i = 0; i < segments; i++)
        {
            float angle = 2f * Mathf.PI * i / segments;
            float x = Mathf.Cos(angle) * radius;
            float y = Mathf.Sin(angle) * radius;

            vertices.Add(new Vector3(x, y, z));
        }
    }

    // --------------------------------------------------
    // CLEAR
    // --------------------------------------------------

    /**
        Clears the complete grid visualization, resets all object pools
        and removes buffered visualization and smoothing data.
    */
    public void ClearVisualization()
    {
        pendingAckFrameId = -1;

        freeArrows.Clear();

        foreach (GameObject arrow in allArrows)
        {
            if (arrow != null)
            {
                arrow.SetActive(false);
                freeArrows.Enqueue(arrow);
            }
        }

        activeArrows.Clear();
        smoothedDirections.Clear();
        seenThisUpdate.Clear();

        lock (jsonLock)
        {
            latestJson = null;
            hasNewJson = false;
        }
    }

    /**
        Clears the current visualization when this component
        becomes disabled.
    */
    private void OnDisable()
    {
        ClearVisualization();
    }

    /**
        Stops the UDP receiver, closes the UDP connection,
        releases visualization resources and destroys the
        dynamically created arrow mesh.
    */
    private void OnDestroy()
    {
        udpRunning = false;

        if (flowUdpClient != null)
        {
            flowUdpClient.Close();
            flowUdpClient = null;
        }

        if (flowUdpThread != null && flowUdpThread.IsAlive)
        {
            flowUdpThread.Join(500);
        }
        flowUdpThread = null;

        if (arrowMesh != null)
        {
            Destroy(arrowMesh);
            arrowMesh =null;
        }
    }
}