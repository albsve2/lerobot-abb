MODULE LeRobotEGM
    ! EGM joint mode for lerobot-robot-abb.
    ! The PC runs EgmClient and answers each EGM packet with six joint targets in degrees.
    ! Controller config: UDP device "LeRobotPC" pointing at the PC, port 6510.
    ! Uses the "default" External Motion Interface Data, which every controller has.

    VAR egmident egmID1;

    ! Convergence window per joint, in degrees.
    CONST egm_minmax egm_minmax_joint := [-0.5, 0.5];

    ! Start pose before EGM takes over (same as the wave system).
    CONST jointtarget hem := [[-3.63, 16.33, 45.59, 0.49, 28.76, 90.0],
                              [9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    PROC main()
        AccSet 100, 100;
        MoveAbsJ hem, v100, fine, tool0;

        WHILE TRUE DO
            EGMReset egmID1;
            EGMGetId egmID1;
            WaitTime 0.1;
            EGMSetupUC ROB_1, egmID1, "default", "LeRobotPC" \Joint;
            EGMActJoint egmID1 \Tool:=tool0 \WObj:=wobj0
                \J1:=egm_minmax_joint \J2:=egm_minmax_joint \J3:=egm_minmax_joint
                \J4:=egm_minmax_joint \J5:=egm_minmax_joint \J6:=egm_minmax_joint
                \MaxSpeedDeviation:=20;
            EGMRunJoint egmID1, EGM_STOP_HOLD \J1 \J2 \J3 \J4 \J5 \J6
                \CondTime:=3600 \RampInTime:=0.1;
            EGMReset egmID1;
        ENDWHILE
    ENDPROC
ENDMODULE
