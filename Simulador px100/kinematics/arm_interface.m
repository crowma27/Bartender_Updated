%   arm_interface.m
%   Interface to a simulated robot in CoppeliaSim simulator
%   2026/09/16
%   % Copyright (C) 2026
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt

classdef arm_interface < handle
    properties (Access = private)
        sim

        jointHandle  % 1,2,...,4 handle for each of the joints of the manipulator
        HandHandle   % handle for the hand object
        number_of_joints  % variable indicating the number of joints of the manipulator arm
        MinJointPos       % vector indicating the minimum position allowed for the joint i
        MaxJointPos       % vector indicating the maximun position allowed for the joint i
    end

    methods
        % Classe constructor
        function [obj,error] = arm_interface(sim_obj,robot_name)
            error = 0;

            client = sim_obj.get_connection();
            obj.sim = client.require('sim');

            %% Get objects handles

            %Get Arm Handle
            if obj.sim.getObject(robot_name) == -1
                disp('ERROR: Failed getting robot handle');
                error = 1;
                return;
            end

            %arm joints handles
            jointName{1} = '/waist';
            jointName{2} = '/shoulder';
            jointName{3} = '/elbow';
            jointName{4} = '/wrist_angle';
            obj.number_of_joints = numel(jointName);

            for j=1:obj.number_of_joints
                obj.jointHandle{j}=obj.sim.getObject(jointName{j});
                if(obj.jointHandle{j}==-1)
                    disp('ERROR: Failed getting joint handle');
                    error = 1;
                    return
                end
            end

            fingerName{1} = '/left_finger';
            fingerName{2} = '/right_finger';
            %Get Fingers Handles
            for m=1:2
                obj.HandHandle{m} = obj.sim.getObject(fingerName{m});
                if(obj.HandHandle{m}==-1)
                    disp('ERROR: Failed getting finger handle');
                    error = 1;
                    return;
                end
            end
        end

        %Function that allows you to get the arm characteristics
        function [Link,MinPositionJoint,MaxPositionJoint] = get_RobotCharacteristics(obj)
            %Min and max joint value for each joint
            MinPositionJoint(1)=-180*pi/180;
            MinPositionJoint(2)=-111*pi/180;
            MinPositionJoint(3)=-121*pi/180;
            MinPositionJoint(4)=-100*pi/180;
            MaxPositionJoint(1)=180*pi/180;
            MaxPositionJoint(2)=107*pi/180;
            MaxPositionJoint(3)=92*pi/180;
            MaxPositionJoint(4)=123*pi/180;
            %Links lenghts
            Link(1)=0.08945;
            Link(2)=0.1;
            Link(3)=0.035;
            Link(4)=0.1;
            Link(5)=0.12915;
            obj.MinJointPos = MinPositionJoint;
            obj.MaxJointPos = MaxPositionJoint;
        end

        %Function that allows you to set the joints from the arm
        function error = set_joints(obj, armJoints) %armJoints (1-4) in rad
            error = 0;
            for i = 1:obj.number_of_joints
                if armJoints(i)<obj.MinJointPos(i) || armJoints(i)>obj.MaxJointPos(i)
                    disp('ERROR: value outside the limits of the joints');
                    error = 1;
                    return;
                else
                    obj.sim.setJointTargetPosition(obj.jointHandle{i},armJoints(i));
                end
            end
        end

        function armJoints = get_joints(obj)
            armJoints = zeros(1, obj.number_of_joints);
            for i = 1:obj.number_of_joints
                %Read from joints
                armJoints(i)=obj.sim.getJointPosition(obj.jointHandle{i});
            end
        end

        %Functions that allows close the hand
        function close_hand(obj, minForce, speed)
            for k = 1:2
                finger = obj.HandHandle{k};
                % Preserva um limite da cena que ja seja superior ao pedido.
                force = max(abs(obj.sim.getJointTargetForce(finger)), minForce);
                obj.sim.setJointTargetForce(finger, force, false);
            end
            obj.sim.setJointTargetVelocity(obj.HandHandle{1}, -speed);
            obj.sim.setJointTargetVelocity(obj.HandHandle{2}, speed);
        end

        function hold_hand(obj, compression)
            % Um alvo ligeiramente mais fechado mantem pressao sobre o copo.
            closingDirection = [-1, 1];
            for k = 1:2
                finger = obj.HandHandle{k};
                position = obj.sim.getJointPosition(finger);
                obj.sim.setObjectInt32Param(finger, obj.sim.jointintparam_dynctrlmode, obj.sim.jointdynctrl_position);
                obj.sim.setJointTargetPosition(finger, position + closingDirection(k)*compression);
            end
        end

        %Functions that allows open the hand
        function open_hand(obj, speed)
            if nargin < 2, speed = 0.05; end
            % Volta ao controlo de velocidade para abrir e para a proxima pega.
            for k = 1:2
                obj.sim.setObjectInt32Param(obj.HandHandle{k}, obj.sim.jointintparam_dynctrlmode, obj.sim.jointdynctrl_velocity);
            end
            obj.sim.setJointTargetVelocity(obj.HandHandle{1}, speed);
            obj.sim.setJointTargetVelocity(obj.HandHandle{2}, -speed);
        end
    end
end
