using System;
using UnityEngine;


/**
    Represents a UDP message containing trajectory data for Unity.
    The message contains a timestamp and a collection of path candidates.
*/
[Serializable]
public class PathMessage
{   
    // only for e2e latency measure
    [SerializeField]
    private int frame_id;

    [SerializeField]
    private long timestamp_ms;

    // Contains all valid trajectory candidates included in the message.
    [SerializeField]
    private Candidate[] candidates;

    //---------------------------------------------
    // Getter
    //---------------------------------------------

    /**
        Returns the Unix timestamp of the received message in milliseconds.
    */
    public long GetTimestampMs()
    {
        return timestamp_ms;
    }

    //---------------------------------------------

    /**
        Returns all trajectory candidates contained in the message.
    */
    public Candidate[] GetCandidates()
    {
        return candidates;
    }

    /**
        Returns frame_id.
    */
    public int GetFrameId()
    {
        return frame_id;
    }
}