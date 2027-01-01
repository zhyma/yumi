MODULE GripperMotion_right

! Software License Agreement (BSD License)
!
! Copyright (c) 2012, Edward Venator, Case Western Reserve University
! Copyright (c) 2012, Jeremy Zoss, Southwest Research Institute
! All rights reserved.
!
! Redistribution and use in source and binary forms, with or without modification,
! are permitted provided that the following conditions are met:
!
!   Redistributions of source code must retain the above copyright notice, this
!       list of conditions and the following disclaimer.
!   Redistributions in binary form must reproduce the above copyright notice, this
!       list of conditions and the following disclaimer in the documentation
!       and/or other materials provided with the distribution.
!   Neither the name of the Case Western Reserve University nor the names of its contributors
!       may be used to endorse or promote products derived from this software without
!       specific prior written permission.
!
! THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY
! EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
! OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT
! SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
! INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
! TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
! BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
! CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY
! WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.


! One producer (ROS_motionServer), one consumer (this task).
! The server writes only when idle. Keep the slot occupied through Hand_*.
PERS num ygOrderR := 1000;
LOCAL CONST num offline := 1000;
LOCAL CONST num releaseCmd := 201;

PROC main()
    VAR num order;

    ygOrderR := offline;
    WHILE TRUE DO
        IF NOT Hand_IsCalibrated() THEN
            TPWrite "Gripper right: waiting for manual calibration.";
            WHILE NOT Hand_IsCalibrated() DO
                WaitTime 0.1;
            ENDWHILE
        ENDIF

        ! No motion on entry or calibration recovery. Drop retained requests.
        next_grasp_target.right := 0;
        ygOrderR := 0;
        WHILE Hand_IsCalibrated() DO
            current_gripper_right := Hand_GetActualPos();
            order := ygOrderR;
            IF order <> 0 THEN
                IF order = releaseCmd THEN
                    ! Stop drive only on an addressed zero. No position guarantee.
                    Hand_Stop;
                    Hand_SetHoldForce 0;
                ELSEIF Abs(order) <= 200 AND order = Round(order) THEN
                    Hand_SetMaxSpeed 20;
                    IF order > 0 THEN
                        Hand_GripInward \holdForce:=(order / 10);
                    ELSE
                        Hand_GripOutward \holdForce:=(-order / 10);
                    ENDIF
                ELSE
                    ErrWrite \W, "Gripper right", "Invalid internal command discarded.";
                ENDIF
                ygOrderR := 0;
            ENDIF
            WaitTime 0.02;
        ENDWHILE
        ygOrderR := offline;
    ENDWHILE
ERROR
    ygOrderR := offline;
    ErrWrite \W, "Gripper right", "Hand command failed. No automatic retry.";
    RAISE;
ENDPROC

ENDMODULE
