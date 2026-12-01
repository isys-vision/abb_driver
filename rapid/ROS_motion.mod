MODULE ROS_motion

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

LOCAL CONST zonedata DEFAULT_CORNER_DIST := z10;
LOCAL VAR num trajectory_size := 0;
LOCAL VAR intnum intr_new_trajectory;
LOCAL VAR jointtarget curr_jnt;

! the joint offset data (ROS_use_joint_offsets, ROS_joint_offsets) is
! configured in the shared sysmodule ROS_common.sys, so the state server
! can apply the same offsets to the reported robot state

PROC main()
    VAR num current_index;
    ! default speed, be careful when increasing this. By default, all movements use this fixed velocity.
    VAR speeddata move_speed := v1000;
    VAR zonedata stop_mode;
    VAR bool skip_move;
    ! isDebug can be set to FALSE if less output should be printed to the TP
    isDebug := TRUE;

    ! show configured joint offsets on the pendant for information
    IF (ROS_use_joint_offsets) THEN
        TPWrite "Joint offsets active [deg]: "
            + ValToStr(ROS_joint_offsets{1}) + ", " + ValToStr(ROS_joint_offsets{2})
            + ", " + ValToStr(ROS_joint_offsets{3}) + ", " + ValToStr(ROS_joint_offsets{4})
            + ", " + ValToStr(ROS_joint_offsets{5}) + ", " + ValToStr(ROS_joint_offsets{6});
    ENDIF

    ! set up interrupt to watch for new trajectory
    IDelete intr_new_trajectory;
    ! clear interrupt handler, in case restarted with ExitCycle
    CONNECT intr_new_trajectory WITH new_trajectory_handler;
    IPers ROS_new_trajectory, intr_new_trajectory;

    WHILE true DO
        !WaitUntil ROS_new_trajectory \PollRate := 0.01;
        !init_trajectory;
        ! check for new trajectory
        IF(ROS_new_trajectory) THEN
            init_trajectory;
        ENDIF

        ! check if robot should take control
        ! we are setting a digital output in mikado and then wait until it is reset
        ! in the meantime the robot can do whatever it wants
        !IF MIK_DO3 = 1 THEN
        !    TPWrite "Robot taking control";
			!MoveJ p9, v1000, z50, tool0;
			!MoveJ p19, v1000, z50, tool0;
			!MoveJ p10, v1000, z50, tool0;
		!	WaitRob \InPos;
        !    InvertDO MIK_DO3;
        !ENDIF

        ! execute all points in this trajectory
        IF (trajectory_size > 0) THEN
            FOR current_index FROM 1 TO trajectory_size DO
                skip_move := (current_index = 1) AND is_near(traj_buffer{current_index}, 0.1, 0.1);

                IF (current_index = trajectory_size) THEN
                    ! use fine move at last point. Maybe switch to z0+ depending on application
                    stop_mode := fine;
                ELSE
                    ! assume we're smoothing between points
                    stop_mode := DEFAULT_CORNER_DIST;
                ENDIF

                IF (current_index = 1) THEN
                    is_not_receiving_traj := TRUE;
                ENDIF

                ! Execute move command
                IF (NOT skip_move) THEN
                    !MoveAbsJ target, move_speed, \T:=trajectory{current_index}.duration, stop_mode, tool0;
                    ! apply configured joint offsets (target - offset, see ROS_common.sys)
                    MoveAbsJ apply_joint_offsets(traj_buffer{current_index}), move_speed, stop_mode, tool0;
                    !SpeedRefresh 30;
                ENDIF
            ENDFOR
            WaitRob \InPos;
            robotAtGoal := TRUE;
            ! trajectory done
            trajectory_size := 0;
        ENDIF
        ! Throttle loop while waiting for new command
        WaitTime 0.01;
    ENDWHILE
ERROR
    ErrWrite \W, "Motion Error", "Error executing motion.  Aborting trajectory.";
    abort_trajectory;
ENDPROC

LOCAL PROC init_trajectory()
    clear_path;
    robotAtGoal := FALSE;
    ! acquire data-lock
    WaitTestAndSet ROS_trajectory_lock;
    trajectory_size := traj_size_pers;
    ROS_new_trajectory := FALSE;
    ROS_trajectory_lock := FALSE;
ENDPROC

LOCAL FUNC bool is_near(jointtarget target, num deg_tol, num mm_tol)
    VAR jointtarget cmd_target;

    ! compare against the offset-corrected (command space) target, so the first
    ! trajectory point is only skipped when the robot already stands there
    cmd_target := apply_joint_offsets(target);
    curr_jnt := CJointT();

    ! either an external axis is unconfigured/not present OR if it is, then it must be close enough
    RETURN ( ABS(curr_jnt.robax.rax_1 - cmd_target.robax.rax_1) < deg_tol )
       AND ( ABS(curr_jnt.robax.rax_2 - cmd_target.robax.rax_2) < deg_tol )
       AND ( ABS(curr_jnt.robax.rax_3 - cmd_target.robax.rax_3) < deg_tol )
       AND ( ABS(curr_jnt.robax.rax_4 - cmd_target.robax.rax_4) < deg_tol )
       AND ( ABS(curr_jnt.robax.rax_5 - cmd_target.robax.rax_5) < deg_tol )
       AND ( ABS(curr_jnt.robax.rax_6 - cmd_target.robax.rax_6) < deg_tol )
       AND ( (curr_jnt.extax.eax_a = 9E9) OR (ABS(curr_jnt.extax.eax_a - target.extax.eax_a) < mm_tol) )
       AND ( (curr_jnt.extax.eax_b = 9E9) OR (ABS(curr_jnt.extax.eax_b - target.extax.eax_b) < mm_tol) )
       AND ( (curr_jnt.extax.eax_c = 9E9) OR (ABS(curr_jnt.extax.eax_c - target.extax.eax_c) < mm_tol) )
       AND ( (curr_jnt.extax.eax_d = 9E9) OR (ABS(curr_jnt.extax.eax_d - target.extax.eax_d) < mm_tol) );
ENDFUNC

!------------------------------------------------------------------------------
! Converts a trajectory point from the joint space ROS works in (true/model
! joint values) into the values to command to the controller, by SUBTRACTING
! the configured joint offsets (ROS_joint_offsets, see ROS_common.sys):
!     commanded value = target value - offset
! This mirrors the +offset correction of the reported state in ROS_stateServer,
! so commanded targets and reported state always use the same joint space.
!------------------------------------------------------------------------------
LOCAL FUNC jointtarget apply_joint_offsets(jointtarget target)
    VAR jointtarget cmd_target;

    cmd_target := target;
    IF (ROS_use_joint_offsets) THEN
        cmd_target.robax.rax_1 := cmd_target.robax.rax_1 - ROS_joint_offsets{1};
        cmd_target.robax.rax_2 := cmd_target.robax.rax_2 - ROS_joint_offsets{2};
        cmd_target.robax.rax_3 := cmd_target.robax.rax_3 - ROS_joint_offsets{3};
        cmd_target.robax.rax_4 := cmd_target.robax.rax_4 - ROS_joint_offsets{4};
        cmd_target.robax.rax_5 := cmd_target.robax.rax_5 - ROS_joint_offsets{5};
        cmd_target.robax.rax_6 := cmd_target.robax.rax_6 - ROS_joint_offsets{6};
    ENDIF
    RETURN cmd_target;
ENDFUNC

LOCAL PROC abort_trajectory()
    ! "clear" local trajectory
    trajectory_size := 0;
    ! restart program
    ExitCycle;
ENDPROC

LOCAL PROC clear_path()
    ! IF ( NOT (IsStopMoveAct(\FromMoveTask) OR IsStopMoveAct(\FromNonMoveTask)) )
    !    StopMove;          ! stop any active motions
    ClearPath;             ! clear queued motion commands
    !StartMove;             ! re-enable motions
ENDPROC

LOCAL TRAP new_trajectory_handler
    IF (NOT ROS_new_trajectory) THEN
        RETURN;
    ENDIF
    abort_trajectory;
ENDTRAP

ENDMODULE
