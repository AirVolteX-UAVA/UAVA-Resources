;; Auto-generated. Do not edit!


(when (boundp 'offb_pkg::ctrl_mode)
  (if (not (find-package "OFFB_PKG"))
    (make-package "OFFB_PKG"))
  (shadow 'ctrl_mode (find-package "OFFB_PKG")))
(unless (find-package "OFFB_PKG::CTRL_MODE")
  (make-package "OFFB_PKG::CTRL_MODE"))

(in-package "ROS")
;;//! \htmlinclude ctrl_mode.msg.html


(defclass offb_pkg::ctrl_mode
  :super ros::object
  :slots (_ctrl_mode ))

(defmethod offb_pkg::ctrl_mode
  (:init
   (&key
    ((:ctrl_mode __ctrl_mode) 0)
    )
   (send-super :init)
   (setq _ctrl_mode (round __ctrl_mode))
   self)
  (:ctrl_mode
   (&optional __ctrl_mode)
   (if __ctrl_mode (setq _ctrl_mode __ctrl_mode)) _ctrl_mode)
  (:serialization-length
   ()
   (+
    ;; uint8 _ctrl_mode
    1
    ))
  (:serialize
   (&optional strm)
   (let ((s (if strm strm
              (make-string-output-stream (send self :serialization-length)))))
     ;; uint8 _ctrl_mode
       (write-byte _ctrl_mode s)
     ;;
     (if (null strm) (get-output-stream-string s))))
  (:deserialize
   (buf &optional (ptr- 0))
   ;; uint8 _ctrl_mode
     (setq _ctrl_mode (sys::peek buf ptr- :char)) (incf ptr- 1)
   ;;
   self)
  )

(setf (get offb_pkg::ctrl_mode :md5sum-) "c06f1291117c279eb274b23f3cd8f54a")
(setf (get offb_pkg::ctrl_mode :datatype-) "offb_pkg/ctrl_mode")
(setf (get offb_pkg::ctrl_mode :definition-)
      "uint8 ctrl_mode

")



(provide :offb_pkg/ctrl_mode "c06f1291117c279eb274b23f3cd8f54a")


