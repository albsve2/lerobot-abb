MODULE LeRobotEGM
    ! EGM joint mode for lerobot-robot-abb.
    ! The PC runs EgmClient and answers each EGM packet with six joint targets in degrees.
    ! Controller config: UDP device "LeRobotPC" pointing at the PC, port 6510.
    ! Uses the "default" External Motion Interface Data, which every controller has.
    !
    ! Self-healing: RAPID does not block in EGMRunJoint. It watches the session with
    ! EGMGetState and starts a new one if EGM never gets going (no PC yet) or stops
    ! running (PC went away). The robot holds still in between.
    ! Start RAPID and Python in any order.

    VAR egmident egmID1;

    ! Convergence window per joint, in degrees.
    CONST egm_minmax egm_minmax_joint := [-0.5, 0.5];

    ! Seconds a new session may take to start running before it is restarted.
    CONST num start_timeout := 2;

    ! Zimmer MATCH gripper LWR50L-02-00001-A on a MATCH robot module.
    ! tframe: TCP between the fingertips, straight out along the flange z axis.
    ! tload:  mass and centre of gravity, used by GoFa's collision detection.
    ! ESTIMATES: mass = 1.6 kg gripper + 0.3 kg module. TCP z (200 mm) and
    ! centre of gravity z (70 mm) are placeholders. Before running on the real robot:
    ! measure the TCP, and run the LoadIdentify service routine with the gripper on.
    PERS tooldata tZimmer := [TRUE, [[0, 0, 200], [1, 0, 0, 0]],
                              [1.9, [0, 0, 70], [1, 0, 0, 0], 0, 0, 0]];

    ! Home pose (same as the wave system). Not used by main: see go_hem.
    CONST jointtarget hem := [[-3.63, 16.33, 45.59, 0.49, 28.76, 90.0],
                              [9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    ! main never moves the robot by itself. EGM starts wherever the robot stands,
    ! so an automatic restart (for example via RWS) cannot cause an unexpected motion.
    PROC main()
        AccSet 100, 100;
        WHILE TRUE DO
            run_session;
            WaitTime 0.5;
        ENDWHILE
    ENDPROC

    ! Run this on purpose to move to the home pose: set the program pointer to
    ! go_hem (Program Pointer > Set Program Pointer to Routine) and press Start.
    PROC go_hem()
        MoveAbsJ hem, v100, fine, tZimmer;
    ENDPROC

    ! One EGM session. Returns when it never started or when it stopped running.
    PROC run_session()
        VAR num waited := 0;

        EGMReset egmID1;
        EGMGetId egmID1;
        EGMSetupUC ROB_1, egmID1, "default", "LeRobotPC" \Joint \CommTimeout:=1;
        EGMActJoint egmID1 \Tool:=tZimmer \WObj:=wobj0
            \J1:=egm_minmax_joint \J2:=egm_minmax_joint \J3:=egm_minmax_joint
            \J4:=egm_minmax_joint \J5:=egm_minmax_joint \J6:=egm_minmax_joint
            \MaxSpeedDeviation:=20;

        ! \NoWaitCond: start the session and continue, so RAPID can watch it.
        EGMRunJoint egmID1, EGM_STOP_HOLD \NoWaitCond \J1 \J2 \J3 \J4 \J5 \J6
            \CondTime:=3600 \RampInTime:=0.1;

        ! Wait for the PC to start answering.
        WHILE EGMGetState(egmID1) <> EGM_STATE_RUNNING AND waited < start_timeout DO
            WaitTime 0.1;
            waited := waited + 0.1;
        ENDWHILE

        ! Stay here as long as the PC keeps the session running.
        WHILE EGMGetState(egmID1) = EGM_STATE_RUNNING DO
            WaitTime 0.1;
        ENDWHILE

        EGMStop egmID1, EGM_STOP_HOLD;
        EGMReset egmID1;
    ERROR
        IF ERRNO = ERR_UDPUC_COMM THEN
            ! If EGM does report a communication error, handle it the same way.
            EGMReset egmID1;
            RETURN;
        ENDIF
        ! Any other error stops the program so it gets noticed.
        RAISE;
    ENDPROC
ENDMODULE
