function xi = forward_kinematics(Ta_num)
    
    
%calcoliamo postura e orientazione dell'end effector

    p = Ta_num(1:3,4);
    
    orient = eulerZYX(Ta_num);
    
    xi = [p; orient];


end