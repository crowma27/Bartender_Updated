%   simulator_interface.m
%   Interface to simulator in CoppeliaSim simulator
%   2026/09/16
%   % Copyright (C) 2026
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt

classdef simulator_interface < handle

    properties (Access = private)
        client
        sim
        CameraHandle
    end

    methods
        % Create a connection handler to the Simulation scene
        %Start handles for objects
        function [obj,error] = simulator_interface()
            error = 0;
            %Start Communication
            obj.client = RemoteAPIClient();
            obj.sim = obj.client.require('sim');
            obj.CameraHandle = obj.sim.getObject('/Vision_sensor');
            if obj.CameraHandle == -1
                disp('ERROR: Failed getting camera handle');
                error = 1;
            end
        end

        %Function that allows the simulation to be started in CoppeliaSim
        function start_simulation(obj)
            obj.sim.setStepping(true);
            obj.sim.startSimulation();
        end

        %Function that triggers the next simulation step
        function step_simulation(obj)
            obj.sim.step();
        end

        function client = get_connection(obj)
            client = obj.client;
        end

        function image = get_camera_information(obj)
            [imageData, resolution] = obj.sim.getVisionSensorImg(obj.CameraHandle);
            width = resolution{1};
            height = resolution{2};
            image = flip(permute(reshape(imageData, 3, width, height), [3 2 1]), 1);
        end

        %Function that ends the class
        function terminate(obj)
            obj.sim.stopSimulation();
        end
    end
end
