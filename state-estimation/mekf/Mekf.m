classdef Mekf
    properties
        FirstName % First name of the person
        LastName  % Last name of the person
        Age       % Age of the person
        Gender    % Gender of the person
    end
    
    methods
        % Constructor
        function obj = Person(firstName, lastName, age, gender)
            if nargin > 0
                obj.FirstName = firstName;
                obj.LastName = lastName;
                obj.Age = age;
                obj.Gender = gender;
            end
        end
        
        % Method to display full name
        function fullName = getFullName(obj)
            fullName = [obj.FirstName, ' ', obj.LastName];
        end
        
        % Method to update age
        function obj = updateAge(obj, newAge)
            if newAge >= 0
                obj.Age = newAge;
            else
                error('Age must be a non-negative value');
            end
        end
        
        % Method to display person information
        function displayInfo(obj)
            fprintf('Name: %s\n', obj.getFullName());
            fprintf('Age: %d\n', obj.Age);
            fprintf('Gender: %s\n', obj.Gender);
        end
    end
end
