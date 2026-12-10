;; Auto-generated. Do not edit!


(when (boundp 'wire_tracker_detect_msgs::ObjectCameraDetectResult)
  (if (not (find-package "WIRE_TRACKER_DETECT_MSGS"))
    (make-package "WIRE_TRACKER_DETECT_MSGS"))
  (shadow 'ObjectCameraDetectResult (find-package "WIRE_TRACKER_DETECT_MSGS")))
(unless (find-package "WIRE_TRACKER_DETECT_MSGS::OBJECTCAMERADETECTRESULT")
  (make-package "WIRE_TRACKER_DETECT_MSGS::OBJECTCAMERADETECTRESULT"))

(in-package "ROS")
;;//! \htmlinclude ObjectCameraDetectResult.msg.html


(defclass wire_tracker_detect_msgs::ObjectCameraDetectResult
  :super ros::object
  :slots (_prop _cls_id _track_id _coords ))

(defmethod wire_tracker_detect_msgs::ObjectCameraDetectResult
  (:init
   (&key
    ((:prop __prop) 0.0)
    ((:cls_id __cls_id) 0)
    ((:track_id __track_id) 0)
    ((:coords __coords) ())
    )
   (send-super :init)
   (setq _prop (float __prop))
   (setq _cls_id (round __cls_id))
   (setq _track_id (round __track_id))
   (setq _coords __coords)
   self)
  (:prop
   (&optional __prop)
   (if __prop (setq _prop __prop)) _prop)
  (:cls_id
   (&optional __cls_id)
   (if __cls_id (setq _cls_id __cls_id)) _cls_id)
  (:track_id
   (&optional __track_id)
   (if __track_id (setq _track_id __track_id)) _track_id)
  (:coords
   (&rest __coords)
   (if (keywordp (car __coords))
       (send* _coords __coords)
     (progn
       (if __coords (setq _coords (car __coords)))
       _coords)))
  (:serialization-length
   ()
   (+
    ;; float32 _prop
    4
    ;; int32 _cls_id
    4
    ;; int32 _track_id
    4
    ;; wire_tracker_detect_msgs/CameraCoordinate[] _coords
    (apply #'+ (send-all _coords :serialization-length)) 4
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; float32 _prop
       (sys::poke _prop (send s :buffer) (send s :count) :float) (incf (stream-count s) 4)
     ;; int32 _cls_id
       (write-long _cls_id s)
     ;; int32 _track_id
       (write-long _track_id s)
     ;; wire_tracker_detect_msgs/CameraCoordinate[] _coords
     (write-long (length _coords) s)
     (dolist (elem _coords)
       (send elem :serialize s)
       )
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; float32 _prop
     (setq _prop (sys::peek buf ptr- :float)) (incf ptr- 4)
   ;; int32 _cls_id
     (setq _cls_id (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; int32 _track_id
     (setq _track_id (sys::peek buf ptr- :integer)) (incf ptr- 4)
   ;; wire_tracker_detect_msgs/CameraCoordinate[] _coords
   (let (n)
     (setq n (sys::peek buf ptr- :integer)) (incf ptr- 4)
     (setq _coords (let (r) (dotimes (i n) (push (instance wire_tracker_detect_msgs::CameraCoordinate :init) r)) r))
     (dolist (elem- _coords)
     (send elem- :deserialize buf ptr-) (incf ptr- (send elem- :serialization-length))
     ))
   ;;
   self)
  )

(setf (get wire_tracker_detect_msgs::ObjectCameraDetectResult :md5sum-) "d57e6ddf5eeead3cd6622115e02056f5")
(setf (get wire_tracker_detect_msgs::ObjectCameraDetectResult :datatype-) "wire_tracker_detect_msgs/ObjectCameraDetectResult")
(setf (get wire_tracker_detect_msgs::ObjectCameraDetectResult :definition-)
      "float32 prop
int32 cls_id
int32 track_id
CameraCoordinate[] coords
================================================================================
MSG: wire_tracker_detect_msgs/CameraCoordinate
float32 x
float32 y
float32 z

")



(provide :wire_tracker_detect_msgs/ObjectCameraDetectResult "d57e6ddf5eeead3cd6622115e02056f5")


