classdef UnitTestLQR < matlab.unittest.TestCase

    methods (Test)

        function test_time_of_flight(testCase, min_time, max_time)
        % test_time_of_flight Verify expected time after launch

            log = load(testCase.output_file, 'time');
            testCase.verifyTrue(log.time(end) >= min_time);
            testCase.verifyTrue(log.time(end) <= max_time);

        end

        function test_apogee(testCase, min_apogee, max_apogee)
            % test_time_of_flight Verify expected apogee
    
                log = load(testCase.output_file, 'time');
                testCase.verifyTrue(log.time(end) >= min_time);
                testCase.verifyTrue(log.time(end) <= max_time);
    
        end



    end

end