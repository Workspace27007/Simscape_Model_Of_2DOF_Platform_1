classdef System_2DOF < matlab.System
    % Система расчета угловых положений узла двигатель - редуктор - вал (3 двигателя), в зависимости
    % от требуемого положения платформы ( 2 степени свободы )
    %
    % This template includes the minimum set of functions required
    % to define a System object with discrete state.

    % Public, tunable properties
    properties
    % Плечо l1
    l1 = 68;
    % Плечо l2
    l2 = 315;
    % Расстояние от точки шарнира задней пары двигателей до шарнира переднего
    % двигателя oZ ССК
    z1 = 380;
    % Расстояние от точки шарнира левого заднего двигателя до правого
    % заднего двигателя oX ССК
    % двигателя oX
    z2 = 330;
    
    
    %
    
    
    end

    properties(DiscreteState)

    end

    % Pre-computed constants
    properties(Access = private)
    x = 0;
    Gam_conduct_deg = 0;
    Tet_conduct_deg = 0;
    end
    methods
        function rVal = SatFree(obj,val,min,max)
          rVal = val;
          if (val > max)
              rVal = max;
          elseif(val < min)
              rVal = min;
          end
        end
        
        function A_deg = Slid_ang_A(obj,x_mm)
            % https://ru.wikipedia.org/wiki/%D0%9A%D1%80%D0%B8%D0%B2%D0%BE%D1%88%D0%B8%D0%BF%D0%BD%D0%BE-%D1%88%D0%B0%D1%82%D1%83%D0%BD%D0%BD%D1%8B%D0%B9_%D0%BC%D0%B5%D1%85%D0%B0%D0%BD%D0%B8%D0%B7%D0%BC
            % исходя из формулы ниже находим требуемый угол ( ссылка на вики)
            % l^2 = r^2 +x^2-2*r*x*cos(A); 
            % l =  l2, r = l1, x =  x_mm 
            %С перестраховочкой на комплексные числа
            %
            Ac = SatFree(obj,(obj.l1^2+x_mm^2-obj.l2^2)/(2*obj.l1*x_mm),-1,1);
            
            A_deg = rad2deg(acos(Ac));
            
        end
        
        function [Fi_front_deg,Fi_right_deg,Fi_left_deg] = GamFirst_oZ(obj)
            
            Gam_conduct_rad = deg2rad(obj.Gam_conduct_deg);
            
            % находим плечо
            b_2 = (sin(Gam_conduct_rad)* obj.z1)/2;
            
            X_front = obj.x ;
            X_right = obj.x + b_2;
            X_left = obj.x - b_2;
            
                                   
            Fi_left_deg = Slid_ang_A(obj,X_left);
            Fi_right_deg = Slid_ang_A(obj,X_right);
            Fi_front_deg = Slid_ang_A(obj,X_front);
            
        end
        
        function [Fi_front_deg,Fi_right_deg,Fi_left_deg] = TetFirst_oX(obj)
        
            Tet_conduct_rad = deg2rad(obj.Tet_conduct_deg);
             Gam_conduct_rad = deg2rad(obj.Gam_conduct_deg);
            
            b32_2 = (sin(Tet_conduct_rad)* obj.z2)/2;
            b_2 = (sin(Gam_conduct_rad)* obj.z1)/2;
                        
            X32_front = obj.x + b32_2;
            
            X32_right = obj.x + b_2 - b32_2;
             
            X32_left = obj.x - b_2 - b32_2;
            
            Fi_left_deg = Slid_ang_A(obj,X32_left);
            Fi_right_deg = Slid_ang_A(obj,X32_right);
            Fi_front_deg = Slid_ang_A(obj,X32_front);
            
        end
    end
    methods(Access = protected)
        function setupImpl(obj)
            % Perform one-time calculations, such as computing constants
            obj.x = sqrt(obj.l2^2-obj.l1^2);
        end

        function [Fi_front_deg,Fi_right_deg,Fi_left_deg] = stepImpl(obj,DoF2_Orientation)
            % Implement algorithm. Calculate y as a function of input u and
            % discrete states.
             obj.Gam_conduct_deg = DoF2_Orientation(1);
             obj.Tet_conduct_deg = DoF2_Orientation(2);
            
           
            [Fi_front_deg,Fi_right_deg,Fi_left_deg]  = TetFirst_oX(obj);            
        end

        function resetImpl(obj)
            % Initialize / reset discrete-state properties
        end

        function [name,name2,name3] = getOutputNamesImpl(obj)
            % Return output port names for System block
            name = 'Fi_front_deg';
            name2 = 'Fi_right_deg';
            name3 = 'Fi_left_deg';
        end
    end
end
