classdef Example

    % Example class template to serve as a reference for building future classes.

    properties 
        % For each property, define its size and variable type as needed
        property1_UNIT     (1,1)  double % A 1x1 double with a unit designation
        property2          (:,1)  double % A nx1 double
    end
    
    methods
        
        function obj = Example(parm1, parm2, parm3)
        %% obj = ClassName(parm1, parm2, parm3)
        %   This is a method header. This commented section will appear in 
        %   the online documentation, so make it neat. In the first 
        %   paragraph, you will write a short description of what the 
        %   method does, and provide any references needed.
        %   
        %   Inputs:
        %       - parm1 (1,1 double): short description of input here 
        %       - parm2 (1,1 double): short description of input here 
        %       - parm3 (1,1 double): short description of input here 
        %
        %   Outputs:
        %       - obj (sonic.ClassName): Description of the object output
        %
        %   Last revised: MM/DD/YYYY
        %   Last author: [Insert author name here]

            arguments
                % This is an argument block. It must contain all of the
                % arguments the go into the function. For each input,
                % validation of the correct size and type is done (if a 
                % size and type is specified), and an error is thrown if
                % the input is not compatible. In addition, we can set
                % default values (as shown with parm3). Read here for more
                % details: 
                % https://www.mathworks.com/help/matlab/matlab_prog/function-argument-validation-1.html
                parm1   (1,1) double
                parm2   (1,1) double
                parm3   (1,1) double = 3
            end

            % Within the instantiation method, complete whatever math is
            % needed to produce the object properties from the inputs. Then
            % assign the properties as such.
            obj.property1 = parm1 + parm2;

            % Line by line commenting is encouraged.
            obj.property2 = parm3;
        end

        function v2_UNIT = method1(obj, v1_UNIT)
        %% v2_UNIT = method1(obj, v1_UNIT)
        %   This is a method that acts on an object of this class. The user
        %   would create an object by calling:
        %   obj = sonic.StyleGuide(p1,p2,p3)
        %   Then this method could be called as:
        %   v2_UNIT = obj.method1(v1_UNIT)
        %   
        %   Inputs:
        %       - obj (1x1 double): short description of input here 
        %       - v1_UNIT (1x1 double): short description of input here 
        %
        %   Outputs:
        %       - v2_UNIT (1,1 double): short description of output
        %
        %   Last revised: MM/DD/YYYY
        %   Last author: [Insert author name here]

            arguments
                obj  (1,1) sonic.StyleGuide
                v1_UNIT   (1,1) double
            end

            v2_UNIT = obj.property1 + v1_UNIT;
        end
    end

    methods (Static)
        % Static methods do NOT act on an object of this class. You can
        % think of a static method section as simply a holder for useful
        % functions.
        function q3 = method2(q1, q2)
        %% q3 = method2(q1, q2)
        %   Insert method description here.
        %   
        %   Inputs:
        %       - q1 (1x1 double): short description of input here 
        %       - q2 (1x1 double): short description of input here 
        %   Outputs:
        %       - q3 (1,1 double): short description of output
        %
        %   Last revised: MM/DD/YYYY
        %   Last author: [Insert author name here]

            arguments
                q1  (1,1) double
                q2  (1,1) double
            end

            q3 = q1*q2;

        end

    end

end