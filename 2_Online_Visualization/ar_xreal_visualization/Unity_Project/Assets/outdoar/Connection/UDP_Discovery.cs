using System;
using System.Collections;
using System.Collections.Concurrent;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using System.Collections;


/**
    ROS TCP usage:
        This class establishes the ROS TCP connection between the XREAL Beam Pro
        and the Raspberry Pi using a lightweight UDP discovery mechanism.
        - https://github.com/unity-technologies/ros-tcp-connector
        - Raspberry Pi <-- ROS-TCP-Connection --> XREAL Beam Pro

        The TCP Connection is used for sending commands between raspi and Beam Pro.
        Flow, Path Visualization and Odometry is managed over udp, because TCP ROS leads to major buffering problems.

 
    Problem:
        The Raspberry Pi automatically knows the phone's IP address after connecting
        to its hotspot. However, the Unity application running on theBeam Pro 
        does not know the Raspberry Pi's IP address and therefore cannot establish 
        the ROS TCP connection directly (at least not with a simple unity command)
 
    Solution:
        When the Raspberry Pi starts, it periodically broadcasts a UDP discovery
        packet containing its identifier message = {macAddress}, default message = {XXX}
        Unity listens for these packets, extracts the sender's IP address from the
        received UDP packet, and uses this information to establish a TCP connection
        to the ROS TCP Endpoint running on the Raspberry Pi.
 */
public class RosTcpViaUdpDiscovery : MonoBehaviour
{   
    // ----------------------------------------------------
    // Connection
    // ----------------------------------------------------
    [Header("UDP-Receiver ROS Beam Pro")]
    [SerializeField]
    private int discoveryPortRos = 50000;
    
    [Header("Raspi TCP Port")]
    [SerializeField]
    private int tcpPortRaspi = 10000;

    [Header("MacAddress Raspi")]
    [SerializeField]
    private string expectedMessage = "XXX";

    private ROSConnection rosConnection;
    private UdpClient udpRaspi;
    private Thread udpListenerThread;

    private string connectedIpAddressRaspi;
    private bool waitingForLinkSwitch = false;
    private string previousIpAddressRaspi;
    private string pendingIpAddressRaspi;

    public bool IsWaitingForLinkSwitch => waitingForLinkSwitch;
    public event Action<string> LinkSwitchSucceeded;

    // ----------------------------------------------------
    // Flags
    // ----------------------------------------------------
    private volatile bool ipAddressDiscovered = false;
    private volatile bool shuttingDown;

    // ----------------------------------------------------
    // IP Address Raspi
    // ----------------------------------------------------
    private string discoveredIpAddressRaspi;




    /**
        This method creates the ros instance.
    */
    private void Awake()
    {
        rosConnection = ROSConnection.GetOrCreateInstance();
        rosConnection.ConnectOnStart = false;
        //rosConnection.ShowHud = false;
    }

    /**
        This method creates an udp socket and 
        then creates a thread that waits for the packets.
    */
    private void Start()
    {
        try
        {
            //create udp socket for raspi to connect to 
            udpRaspi = new UdpClient();

            udpRaspi.Client.SetSocketOption(
                SocketOptionLevel.Socket, 
                SocketOptionName.ReuseAddress, 
                true);

            udpRaspi.Client.Bind(
                new IPEndPoint(
                    IPAddress.Any,
                    discoveryPortRos
                )
            );

            // create thread to listen to new udp packets from raspi
            udpListenerThread = new Thread(ListenForDiscovery)
            {
                IsBackground = true,
                Name = "ROS UDP Discovery"
            };

            udpListenerThread.Start();
        }
        catch (Exception exception)
        {
            Debug.LogError($"[ROS2-TCP-Connector] Creating UDP socket failed: {exception.Message}");
        }
    }

    /**
        This method runs in thread and listens for the proper packet
    */
    private void ListenForDiscovery()
    {
        IPEndPoint sender = new IPEndPoint(IPAddress.Any, 0);

        Debug.Log(
            "[ROS2-TCP-Connector] Listening for incoming UDP packets from raspi ..."
        );

        while (!shuttingDown)
        {
            try
            {
                byte[] data = udpRaspi.Receive(ref sender);
                string message = Encoding.UTF8.GetString(data).Trim();

                if (message != expectedMessage)
                {
                    continue;
                }

                discoveredIpAddressRaspi = sender.Address.ToString();
                ipAddressDiscovered = true;
            }
            catch (Exception exception)
            {
                if (!shuttingDown)
                {
                    Debug.LogError(
                        $"[ROS2-TCP-Connector] Receiving UDP packet failed: {exception.Message}"
                    );
                }

                break;
            }
        }
    }

    /** 
        This method establishes the tcp connection with the raspi via ros2 tcp
    */
    private void Update()
    {
        if (!ipAddressDiscovered)
        {
            return;
        }

        ipAddressDiscovered = false;

        if (string.IsNullOrWhiteSpace(discoveredIpAddressRaspi))
        {
            return;
        }

        // ------------------------------------------
        // LINK SWITCH IN PROGRESS
        // ------------------------------------------

        if (waitingForLinkSwitch)
        {
            // Same IP means discovery still came through old link
            if (discoveredIpAddressRaspi == previousIpAddressRaspi)
            {
                return;
            }

            pendingIpAddressRaspi = discoveredIpAddressRaspi;
            waitingForLinkSwitch = false;

            Debug.Log($"[ROS2-TCP-Connector] New link discovered: {pendingIpAddressRaspi}");

            // Now it is safe to leave old TCP connection
            rosConnection.Disconnect();
            connectedIpAddressRaspi = pendingIpAddressRaspi;
            rosConnection.Connect(connectedIpAddressRaspi, tcpPortRaspi);

            // Tell LinkModeScript that switch succeeded
            LinkSwitchSucceeded?.Invoke(connectedIpAddressRaspi);

            return;
        }

        // ------------------------------------------
        // NORMAL DISCOVERY
        // ------------------------------------------

        if (discoveredIpAddressRaspi == connectedIpAddressRaspi)
        {
            return;
        }

        connectedIpAddressRaspi = discoveredIpAddressRaspi;
        rosConnection.Connect(connectedIpAddressRaspi, tcpPortRaspi);
    }


    public void BeginLinkSwitch()
    {
        previousIpAddressRaspi = connectedIpAddressRaspi;
        pendingIpAddressRaspi = null;
        waitingForLinkSwitch = true;

        Debug.Log(
            $"[ROS2-TCP-Connector] Waiting for discovery over new link. Current IP: {previousIpAddressRaspi}"
        );
    }

    public void CancelLinkSwitch()
    {
        waitingForLinkSwitch = false;
        pendingIpAddressRaspi = null;

        Debug.Log("[ROS2-TCP-Connector] Link switch cancelled.");
    }

    /**
        This method closes connection after the program ends
    */
    private void OnDestroy()
    {
        shuttingDown = true;
        udpRaspi?.Close();

        if (udpListenerThread != null &&
            udpListenerThread.IsAlive)
        {
            udpListenerThread.Join(1500);
        }
    }
}