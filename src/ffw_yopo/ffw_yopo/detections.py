"""Convert optical-frame poses into vision_msgs detections."""
from scipy.spatial.transform import Rotation
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose


def make_detections(header, poses):
    msg = Detection3DArray(header=header)
    for pose in poses:
        det = Detection3D(header=header)
        if pose.track_id:
            det.id = str(pose.track_id)
        center = det.bbox.center
        center.position.x, center.position.y, center.position.z = map(float, pose.position)
        q = center.orientation
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose.rotation).as_quat())
        det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = map(float, pose.size)
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = pose.label
        result.hypothesis.score = pose.score
        result.pose.pose = center
        det.results.append(result)
        msg.detections.append(det)
    return msg
