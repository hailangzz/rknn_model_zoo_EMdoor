; Auto-generated. Do not edit!


(cl:in-package wire_tracker_detect_msgs-msg)


;//! \htmlinclude ObjectCameraDetectResult.msg.html

(cl:defclass <ObjectCameraDetectResult> (roslisp-msg-protocol:ros-message)
  ((prop
    :reader prop
    :initarg :prop
    :type cl:float
    :initform 0.0)
   (cls_id
    :reader cls_id
    :initarg :cls_id
    :type cl:integer
    :initform 0)
   (track_id
    :reader track_id
    :initarg :track_id
    :type cl:integer
    :initform 0)
   (coords
    :reader coords
    :initarg :coords
    :type (cl:vector wire_tracker_detect_msgs-msg:CameraCoordinate)
   :initform (cl:make-array 0 :element-type 'wire_tracker_detect_msgs-msg:CameraCoordinate :initial-element (cl:make-instance 'wire_tracker_detect_msgs-msg:CameraCoordinate))))
)

(cl:defclass ObjectCameraDetectResult (<ObjectCameraDetectResult>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <ObjectCameraDetectResult>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'ObjectCameraDetectResult)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name wire_tracker_detect_msgs-msg:<ObjectCameraDetectResult> is deprecated: use wire_tracker_detect_msgs-msg:ObjectCameraDetectResult instead.")))

(cl:ensure-generic-function 'prop-val :lambda-list '(m))
(cl:defmethod prop-val ((m <ObjectCameraDetectResult>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader wire_tracker_detect_msgs-msg:prop-val is deprecated.  Use wire_tracker_detect_msgs-msg:prop instead.")
  (prop m))

(cl:ensure-generic-function 'cls_id-val :lambda-list '(m))
(cl:defmethod cls_id-val ((m <ObjectCameraDetectResult>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader wire_tracker_detect_msgs-msg:cls_id-val is deprecated.  Use wire_tracker_detect_msgs-msg:cls_id instead.")
  (cls_id m))

(cl:ensure-generic-function 'track_id-val :lambda-list '(m))
(cl:defmethod track_id-val ((m <ObjectCameraDetectResult>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader wire_tracker_detect_msgs-msg:track_id-val is deprecated.  Use wire_tracker_detect_msgs-msg:track_id instead.")
  (track_id m))

(cl:ensure-generic-function 'coords-val :lambda-list '(m))
(cl:defmethod coords-val ((m <ObjectCameraDetectResult>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader wire_tracker_detect_msgs-msg:coords-val is deprecated.  Use wire_tracker_detect_msgs-msg:coords instead.")
  (coords m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <ObjectCameraDetectResult>) ostream)
  "Serializes a message object of type '<ObjectCameraDetectResult>"
  (cl:let ((bits (roslisp-utils:encode-single-float-bits (cl:slot-value msg 'prop))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) bits) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) bits) ostream))
  (cl:let* ((signed (cl:slot-value msg 'cls_id)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let* ((signed (cl:slot-value msg 'track_id)) (unsigned (cl:if (cl:< signed 0) (cl:+ signed 4294967296) signed)))
    (cl:write-byte (cl:ldb (cl:byte 8 0) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) unsigned) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) unsigned) ostream)
    )
  (cl:let ((__ros_arr_len (cl:length (cl:slot-value msg 'coords))))
    (cl:write-byte (cl:ldb (cl:byte 8 0) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 8) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 16) __ros_arr_len) ostream)
    (cl:write-byte (cl:ldb (cl:byte 8 24) __ros_arr_len) ostream))
  (cl:map cl:nil #'(cl:lambda (ele) (roslisp-msg-protocol:serialize ele ostream))
   (cl:slot-value msg 'coords))
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <ObjectCameraDetectResult>) istream)
  "Deserializes a message object of type '<ObjectCameraDetectResult>"
    (cl:let ((bits 0))
      (cl:setf (cl:ldb (cl:byte 8 0) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) bits) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) bits) (cl:read-byte istream))
    (cl:setf (cl:slot-value msg 'prop) (roslisp-utils:decode-single-float-bits bits)))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'cls_id) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
    (cl:let ((unsigned 0))
      (cl:setf (cl:ldb (cl:byte 8 0) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 8) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 16) unsigned) (cl:read-byte istream))
      (cl:setf (cl:ldb (cl:byte 8 24) unsigned) (cl:read-byte istream))
      (cl:setf (cl:slot-value msg 'track_id) (cl:if (cl:< unsigned 2147483648) unsigned (cl:- unsigned 4294967296))))
  (cl:let ((__ros_arr_len 0))
    (cl:setf (cl:ldb (cl:byte 8 0) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 8) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 16) __ros_arr_len) (cl:read-byte istream))
    (cl:setf (cl:ldb (cl:byte 8 24) __ros_arr_len) (cl:read-byte istream))
  (cl:setf (cl:slot-value msg 'coords) (cl:make-array __ros_arr_len))
  (cl:let ((vals (cl:slot-value msg 'coords)))
    (cl:dotimes (i __ros_arr_len)
    (cl:setf (cl:aref vals i) (cl:make-instance 'wire_tracker_detect_msgs-msg:CameraCoordinate))
  (roslisp-msg-protocol:deserialize (cl:aref vals i) istream))))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<ObjectCameraDetectResult>)))
  "Returns string type for a message object of type '<ObjectCameraDetectResult>"
  "wire_tracker_detect_msgs/ObjectCameraDetectResult")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ObjectCameraDetectResult)))
  "Returns string type for a message object of type 'ObjectCameraDetectResult"
  "wire_tracker_detect_msgs/ObjectCameraDetectResult")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<ObjectCameraDetectResult>)))
  "Returns md5sum for a message object of type '<ObjectCameraDetectResult>"
  "d57e6ddf5eeead3cd6622115e02056f5")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'ObjectCameraDetectResult)))
  "Returns md5sum for a message object of type 'ObjectCameraDetectResult"
  "d57e6ddf5eeead3cd6622115e02056f5")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<ObjectCameraDetectResult>)))
  "Returns full string definition for message of type '<ObjectCameraDetectResult>"
  (cl:format cl:nil "float32 prop~%int32 cls_id~%int32 track_id~%CameraCoordinate[] coords~%================================================================================~%MSG: wire_tracker_detect_msgs/CameraCoordinate~%float32 x~%float32 y~%float32 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'ObjectCameraDetectResult)))
  "Returns full string definition for message of type 'ObjectCameraDetectResult"
  (cl:format cl:nil "float32 prop~%int32 cls_id~%int32 track_id~%CameraCoordinate[] coords~%================================================================================~%MSG: wire_tracker_detect_msgs/CameraCoordinate~%float32 x~%float32 y~%float32 z~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <ObjectCameraDetectResult>))
  (cl:+ 0
     4
     4
     4
     4 (cl:reduce #'cl:+ (cl:slot-value msg 'coords) :key #'(cl:lambda (ele) (cl:declare (cl:ignorable ele)) (cl:+ (roslisp-msg-protocol:serialization-length ele))))
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <ObjectCameraDetectResult>))
  "Converts a ROS message object to a list"
  (cl:list 'ObjectCameraDetectResult
    (cl:cons ':prop (prop msg))
    (cl:cons ':cls_id (cls_id msg))
    (cl:cons ':track_id (track_id msg))
    (cl:cons ':coords (coords msg))
))
