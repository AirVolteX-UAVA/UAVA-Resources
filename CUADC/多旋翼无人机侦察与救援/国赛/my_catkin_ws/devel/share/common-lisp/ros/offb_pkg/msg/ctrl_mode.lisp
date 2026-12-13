; Auto-generated. Do not edit!


(cl:in-package offb_pkg-msg)


;//! \htmlinclude ctrl_mode.msg.html

(cl:defclass <ctrl_mode> (roslisp-msg-protocol:ros-message)
  ((ctrl_mode
    :reader ctrl_mode
    :initarg :ctrl_mode
    :type cl:fixnum
    :initform 0))
)

(cl:defclass ctrl_mode (<ctrl_mode>)
  ())

(cl:defmethod cl:initialize-instance :after ((m <ctrl_mode>) cl:&rest args)
  (cl:declare (cl:ignorable args))
  (cl:unless (cl:typep m 'ctrl_mode)
    (roslisp-msg-protocol:msg-deprecation-warning "using old message class name offb_pkg-msg:<ctrl_mode> is deprecated: use offb_pkg-msg:ctrl_mode instead.")))

(cl:ensure-generic-function 'ctrl_mode-val :lambda-list '(m))
(cl:defmethod ctrl_mode-val ((m <ctrl_mode>))
  (roslisp-msg-protocol:msg-deprecation-warning "Using old-style slot reader offb_pkg-msg:ctrl_mode-val is deprecated.  Use offb_pkg-msg:ctrl_mode instead.")
  (ctrl_mode m))
(cl:defmethod roslisp-msg-protocol:serialize ((msg <ctrl_mode>) ostream)
  "Serializes a message object of type '<ctrl_mode>"
  (cl:write-byte (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'ctrl_mode)) ostream)
)
(cl:defmethod roslisp-msg-protocol:deserialize ((msg <ctrl_mode>) istream)
  "Deserializes a message object of type '<ctrl_mode>"
    (cl:setf (cl:ldb (cl:byte 8 0) (cl:slot-value msg 'ctrl_mode)) (cl:read-byte istream))
  msg
)
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql '<ctrl_mode>)))
  "Returns string type for a message object of type '<ctrl_mode>"
  "offb_pkg/ctrl_mode")
(cl:defmethod roslisp-msg-protocol:ros-datatype ((msg (cl:eql 'ctrl_mode)))
  "Returns string type for a message object of type 'ctrl_mode"
  "offb_pkg/ctrl_mode")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql '<ctrl_mode>)))
  "Returns md5sum for a message object of type '<ctrl_mode>"
  "c06f1291117c279eb274b23f3cd8f54a")
(cl:defmethod roslisp-msg-protocol:md5sum ((type (cl:eql 'ctrl_mode)))
  "Returns md5sum for a message object of type 'ctrl_mode"
  "c06f1291117c279eb274b23f3cd8f54a")
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql '<ctrl_mode>)))
  "Returns full string definition for message of type '<ctrl_mode>"
  (cl:format cl:nil "uint8 ctrl_mode~%~%~%"))
(cl:defmethod roslisp-msg-protocol:message-definition ((type (cl:eql 'ctrl_mode)))
  "Returns full string definition for message of type 'ctrl_mode"
  (cl:format cl:nil "uint8 ctrl_mode~%~%~%"))
(cl:defmethod roslisp-msg-protocol:serialization-length ((msg <ctrl_mode>))
  (cl:+ 0
     1
))
(cl:defmethod roslisp-msg-protocol:ros-message-to-list ((msg <ctrl_mode>))
  "Converts a ROS message object to a list"
  (cl:list 'ctrl_mode
    (cl:cons ':ctrl_mode (ctrl_mode msg))
))
