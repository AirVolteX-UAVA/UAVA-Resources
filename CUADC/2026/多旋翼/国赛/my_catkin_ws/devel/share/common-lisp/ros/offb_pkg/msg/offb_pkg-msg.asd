
(cl:in-package :asdf)

(defsystem "offb_pkg-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "ctrl_mode" :depends-on ("_package_ctrl_mode"))
    (:file "_package_ctrl_mode" :depends-on ("_package"))
  ))