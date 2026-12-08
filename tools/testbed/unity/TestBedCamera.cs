using UnityEngine;

/// ros_mobility TEST BED camera: follows the rover from behind and above. Right mouse drag
/// orbits, the wheel zooms, C switches follow / free (free: WASD + QE, shift = fast).
public class TestBedCamera : MonoBehaviour
{
    public float distance = 5f, yaw = 200f, pitch = 22f;
    bool free;
    RoverDriveController rc;

    void LateUpdate()
    {
        if (rc == null) rc = FindFirstObjectByType<RoverDriveController>();
        if (Input.GetKeyDown(KeyCode.C)) free = !free;
        if (Input.GetMouseButton(1))
        {
            yaw += Input.GetAxis("Mouse X") * 4f;
            pitch = Mathf.Clamp(pitch - Input.GetAxis("Mouse Y") * 4f, -10f, 85f);
        }
        distance = Mathf.Clamp(distance * (1f - Input.mouseScrollDelta.y * 0.1f), 1.5f, 60f);
        if (free)
        {
            float sp = (Input.GetKey(KeyCode.LeftShift) ? 20f : 5f) * Time.unscaledDeltaTime;
            var r = Quaternion.Euler(pitch, yaw, 0f);
            Vector3 mv = new Vector3((Input.GetKey(KeyCode.D) ? 1 : 0) - (Input.GetKey(KeyCode.A) ? 1 : 0),
                                     (Input.GetKey(KeyCode.E) ? 1 : 0) - (Input.GetKey(KeyCode.Q) ? 1 : 0),
                                     (Input.GetKey(KeyCode.W) ? 1 : 0) - (Input.GetKey(KeyCode.S) ? 1 : 0));
            transform.position += r * mv * sp;
            transform.rotation = r;
            return;
        }
        if (rc == null || rc.chassis == null) return;
        Vector3 c = rc.chassis.transform.position + Vector3.up * 0.4f;
        var rot = Quaternion.Euler(pitch, yaw, 0f);
        transform.position = c - rot * Vector3.forward * distance;
        transform.LookAt(c);
    }
}
