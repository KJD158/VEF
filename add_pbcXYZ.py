#-*-coding: UTF-8-*-
from abaqusConstants import *
from abaqus import *
from caeModules import *
import json
import os
# Set global path
dir_path = r"E:/CAE2023/ce1"
# 设置日志文件
log_file_name=os.path.join(dir_path, "abaqus_debug.log")
log_file = open(log_file_name, "w")
def log(message):
    log_file.write(message + "\n")
    log_file.flush()
    print(message)

log("开始执行Abaqus脚本")
log("当前工作目录: " + os.getcwd())

# 读取JSON参数文件
try:
    json_path = os.path.join(dir_path, "abaqus_params.json")
    log("尝试读取参数文件: " + json_path)
    with open(json_path, "r") as f:
        params = json.load(f)
    log("成功读取参数文件")
except Exception as e:
    log("读取参数文件失败: " + str(e))
    log("错误详情: " + traceback.format_exc())
    sys.exit(1)
os.chdir(dir_path)
# ------------------- 全局参数设置（集中输入区域）-------------------
model_name = str(params["model_name"])
PartName='Part-1'
StepName='Step-1'
# stepType='Explicit Dynamics Step'
stepType='Explicit Dynamics Step'
BCMode='X-Tension'
Displacement=0.01
Tolerance=0.0005
if params["mode"]==3:
    stepType='Static Step'
def create_all_elements_set(model, set_name='BC-SET-1'):
    # 获取根装配体
    assembly = model.rootAssembly
    e1 = assembly.instances['MATRIX'].elements
    assembly.Set(name=set_name, elements=e1)
    return
    
def run(modelName,PartName,StepName,stepType,BCMode,Displacement,Tolerance):
    #modelName,PartName,BCMode,StepName,Displacement,Tolerance
    # 获得尺寸，确定边界（OK）
    def Get_Cube_dimension(modelName,AllinstanceName):  
        Xmin=[];Xmax=[];Ymin=[];Ymax=[];Zmin=[];Zmax=[]
        for i in range(len(AllinstanceName)):
            node=mdb.models[modelName].rootAssembly.instances[AllinstanceName[i]].nodes
            Xmin.append(node[0].coordinates[0]);Xmax.append(node[0].coordinates[0])
            Ymin.append(node[0].coordinates[1]);Ymax.append(node[0].coordinates[1])
            Zmin.append(node[0].coordinates[2]);Zmax.append(node[0].coordinates[2])
            for j in range(len(node)):
                x=node[j].coordinates[0]
                y=node[j].coordinates[1]
                z=node[j].coordinates[2]
                if(Xmin[i]>x):
                    Xmin[i] =x
                elif(Xmax[i] <x):
                    Xmax[i] =x
                if(Ymin[i] >y):
                    Ymin[i] =y
                elif(Ymax[i] <y):
                    Ymax[i] =y
                if(Zmin[i] >z):
                    Zmin[i] =z
                elif(Zmax[i] <z):
                    Zmax[i] =z
        
            AXmin=min(Xmin);AXmax=max(Xmax);AYmin=min(Ymin);AYmax=max(Ymax);AZmin=min(Zmin);AZmax=max(Zmax)
            
        return(AXmin,AXmax,AYmin,AYmax,AZmin,AZmax)
    
    # 创建参考点（OK）
    def ReferencePoints(modelName,Dimension,BCMode,StepName,Displacement):
        #features
        f=mdb.models[modelName].rootAssembly.features
        
        Xmin=Dimension[0];Xmax=Dimension[1];Ymin=Dimension[2]
        Ymax=Dimension[3];Zmin=Dimension[4];Zmax=Dimension[5]
        BX=Xmax-Xmin;BY=Ymax-Ymin;BZ=Zmax-Zmin
        PointPosition=((1.1*BX+Xmin,0.5*BY+Ymin,0.5*BZ+Zmin),
                        (0.5*BX+Xmin,1.2*BY+Ymin,0.5*BZ+Zmin),
                        (0.5*BX+Xmin,0.5*BY+Ymin,1.3*BZ+Zmin),
                        (0.5*BX+Xmin,0.5*BY+Ymin,1.2*BZ+Zmin),
                        (0.5*BX+Xmin,0.5*BY+Ymin,1.1*BZ+Zmin),
                        (0.5*BX+Xmin,1.1*BY+Ymin,0.5*BZ+Zmin))
                        
        BCName=['Fx','Fy','Fz','Shear_zy','Shear_zx','Shear_yx','Shear_yz','Shear_xz','Shear_xy','Tx','Ty','Yz']
        U123=((Displacement,UNSET,UNSET),
                (UNSET,Displacement,UNSET),
                (UNSET,UNSET,Displacement),
                (UNSET,Displacement,UNSET),
                (Displacement,UNSET,UNSET),
                (Displacement,UNSET,UNSET),)
        for i in range(6):
            #删除现有重名边界条件
            if BCName[i] in f.keys():
                del f[BCName[i]]
            keyRefPointList = f.keys()
            mdb.models[modelName].rootAssembly.ReferencePoint(point=PointPosition[i])
            keyRefPointList2 = f.keys()
            keyRefPoint=[j for j in keyRefPointList2 if j not in keyRefPointList]
            mdb.models[modelName].rootAssembly.features.changeKey(fromName=keyRefPoint[0], toName=BCName[i])
            
            
            
            refPoint = (mdb.models[modelName].rootAssembly.referencePoints[f[BCName[i]].id],)
            mdb.models[modelName].rootAssembly.Set(referencePoints=refPoint, name='Constraints Driver '+BCName[i])
            
            region=mdb.models[modelName].rootAssembly.sets['Constraints Driver '+BCName[i]]
            mdb.models[modelName].rootAssembly.engineeringFeatures.PointMassInertia(name='PointMass '+BCName[i], region=region, mass=1e-09, alpha=0.0, composite=0.0)
            
            
            region = mdb.models[modelName].rootAssembly.sets['Constraints Driver '+BCName[i]]
            mdb.models[modelName].DisplacementBC(
                name=BCName[i], 
                createStepName=StepName,
                region=region,
                u1=U123[i][0],
                u2=U123[i][1],
                u3=U123[i][2],
                ur1=UNSET, 
                ur2=UNSET,
                ur3=UNSET,
                distributionType=UNIFORM, 
                localCsys=None)
            if BCMode !=i+1:
                mdb.models[modelName].boundaryConditions[BCName[i]].suppress()
    
    #
    def MeshHandlingCube(modelName,setName,Dimension,eps):
        Xmin=Dimension[0];Xmax=Dimension[1];Ymin=Dimension[2]
        Ymax=Dimension[3];Zmin=Dimension[4];Zmax=Dimension[5]
        # This functions creates a basic mesh.
        # eps1=abs(Zmax-Zmin)*0.0001
        # eps2=abs(Zmax-Zmin)*0.0001
    
        BX=Xmax-Xmin;BY=Ymax-Ymin;BZ=Zmax-Zmin
    #读取set中的所有节点
        node=mdb.models[modelName].rootAssembly.sets[setName].nodes
    #VEF-角边面
        Allnode={}
        for i in range(8):
            Allnode['node_v'+str(i+1)]=node[1:1]
        
        for i in range(12):
            Allnode['node_E'+str(i+1)]=node[1:1]
    
        FaceName=['XP','XN','YP','YN','ZP','ZN']
        for i in range(6):
            Allnode['node_F'+FaceName[i]]=node[1:1]
            # Allnode['BCnode_F'+FaceName[i]]=node[1:1]
    
        
        for i in range(len(node)):
            x=node[i].coordinates[0]
            y=node[i].coordinates[1]
            z=node[i].coordinates[2]
    #判定几何位置，eps-容差
    #-----------------------------------------------------------------------
            if((abs(x-Xmin)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmin)<eps)):      
                Allnode['node_v1']=node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmin)<eps)):        
                Allnode['node_v2']=node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmin)<eps)):            
                Allnode['node_v3']=node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmin)<eps)):        
                Allnode['node_v4']=node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmax)<eps)):
                Allnode['node_v5']=node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmax)<eps)):
                Allnode['node_v6']=node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmax)<eps)):
                Allnode['node_v7']=node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmax)<eps)):
                Allnode['node_v8']=node[i:i+1]
                                            
            elif((abs(x-Xmin)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                #加法？
                Allnode['node_E1']=Allnode['node_E1']+node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymin)<eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_E2']=Allnode['node_E2']+node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_E3']=Allnode['node_E3']+node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(y-Ymax)<eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_E4']=Allnode['node_E4']+node[i:i+1]
    
            elif((abs(x-Xmin)<eps)and(abs(z-Zmin)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)):
                Allnode['node_E5']=Allnode['node_E5']+node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(z-Zmin)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)):
                Allnode['node_E6']=Allnode['node_E6']+node[i:i+1]
            elif((abs(x-Xmax)<eps)and(abs(z-Zmax)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)):
                Allnode['node_E7']=Allnode['node_E7']+node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(z-Zmax)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)):
                Allnode['node_E8']=Allnode['node_E8']+node[i:i+1]
                
            elif((abs(y-Ymin)<eps)and(abs(z-Zmin)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_E9']=Allnode['node_E9']+node[i:i+1]
            elif((abs(y-Ymax)<eps)and(abs(z-Zmin)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_E10']=Allnode['node_E10']+node[i:i+1]
            elif((abs(y-Ymax)<eps)and(abs(z-Zmax)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_E11']=Allnode['node_E11']+node[i:i+1]
            elif((abs(y-Ymin)<eps)and(abs(z-Zmax)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_E12']=Allnode['node_E12']+node[i:i+1]
                
                
    #-------------------------------------------------------------------------
            elif((abs(x-Xmax)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_FXP']=Allnode['node_FXP']+node[i:i+1]
            elif((abs(x-Xmin)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_FXN']=Allnode['node_FXN']+node[i:i+1]
                
            elif((abs(y-Ymax)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_FYP']=Allnode['node_FYP']+node[i:i+1]
            elif((abs(y-Ymin)<eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)and(abs(z-Zmin)>eps)and(abs(z-Zmax)>eps)):
                Allnode['node_FYN']=Allnode['node_FYN']+node[i:i+1]
    
            elif((abs(z-Zmax)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_FZP']=Allnode['node_FZP']+node[i:i+1]
            elif((abs(z-Zmin)<eps)and(abs(y-Ymin)>eps)and(abs(y-Ymax)>eps)and(abs(x-Xmin)>eps)and(abs(x-Xmax)>eps)):
                Allnode['node_FZN']=Allnode['node_FZN']+node[i:i+1]
    ################################################################################            
    
        for i in range(8):
            #如果不为空，即找到节点，建立节点集
            if len(Allnode['node_v'+str(i+1)])>0:
                mdb.models[modelName].rootAssembly.Set(
                    name='Master Node '+str(i+1),
                    nodes=Allnode['node_v'+str(i+1)])
    
    #-----------------------------------------------------------------------
    
        for i in range(12):
            if len(Allnode['node_E'+str(i+1)])>0:
                EdgeSetLabel=setName+'_edge'+str(i+1)
                # print EdgeSetLabel
                mdb.models[modelName].rootAssembly.Set(
                    name=EdgeSetLabel,
                    nodes=Allnode['node_E'+str(i+1)])
        
        for i in range(6):
            if len(Allnode['node_F'+FaceName[i]])>0:
                FaceSetLabel=setName+'_Face '+FaceName[i]
                # print FaceSetLabel
                mdb.models[modelName].rootAssembly.Set(
                    name=FaceSetLabel,
                    nodes=Allnode['node_F'+FaceName[i]])
            
                        
        print  'FZ',len(Allnode['node_FZN']),len(Allnode['node_FZP'])
        print  'FY',len(Allnode['node_FYN']),len(Allnode['node_FYP'])
        print  'FX',len(Allnode['node_FXN']),len(Allnode['node_FXP'])
        print  'E1',len(Allnode['node_E1']),len(Allnode['node_E2']),len(Allnode['node_E3']),len(Allnode['node_E4'])
        print  'E5',len(Allnode['node_E5']),len(Allnode['node_E6']),len(Allnode['node_E7']),len(Allnode['node_E8'])
        print  'E9',len(Allnode['node_E9']),len(Allnode['node_E10']),len(Allnode['node_E11']),len(Allnode['node_E12'])
        # ##########################################
        # Tagging the nodes from the collected sets.
        # ##########################################
    
        # Set of nodes.
        
        NodeName=['I','II','III','IV','V','VI','VII','VIII','IX','X','XI','XII']
        for i in range(12):
            
            EdgeSetLabel=setName+'_edge'+str(i+1)
            if mdb.models[modelName].rootAssembly.sets.has_key(EdgeSetLabel):
                # print 'EdgeSetLabel',EdgeSetLabel
                Allnode['Enode'+NodeName[i]]=mdb.models[modelName].rootAssembly.sets[EdgeSetLabel].nodes
                # print len(Allnode['Enode'+NodeName[i]])
            else :
                Allnode['Enode'+NodeName[i]]=[]
                
        for ii in range(3):
            k=4*ii
            NodeNameTmp=['Enode'+NodeName[k],'Enode'+NodeName[k+1],'Enode'+NodeName[k+2],'Enode'+NodeName[k+3]]
            X_Y_Z=[2,1,0]
            # print 'NodeNameTmp',NodeNameTmp
            maxIndex = len(Allnode[NodeNameTmp[0]])
            countII = [0,0,0]   
            # print 'maxIndex',maxIndex
            for i in range(maxIndex):
                z_1 = Allnode[NodeNameTmp[0]][i].coordinates[X_Y_Z[ii]]
                # Tag the node in any case.         
                nodeLabel = setName+'_E_node_'+NodeName[k]+'_'+str(i+1)
                # print 'nodeLabel',nodeLabel
                mdb.models[modelName].rootAssembly.Set(
                    name=nodeLabel,
                    nodes=Allnode[NodeNameTmp[0]][(i):(i+1)])               
                for iii in range(3):
                    maxIndexTarget = len(Allnode[NodeNameTmp[iii+1]])
                    for j in range(maxIndexTarget):
                        z_2 = Allnode[NodeNameTmp[iii+1]][j].coordinates[X_Y_Z[ii]]
                        distance=abs(z_1-z_2)
                        if (distance<=eps):
                            countII[iii] = countII[iii] + 1
                            nodeLabel = setName+'_E_node_'+NodeName[k+iii+1]+'_'+str(i+1)
                            mdb.models[modelName].rootAssembly.Set(
                                name=nodeLabel,
                                nodes=Allnode[NodeNameTmp[iii+1]][(j):(j+1)])
                            indexNumberToRemove = j
                            break                   
                    # Assume a break had occured.
                    # Remove the matched element in target list.
                    Allnode[NodeNameTmp[iii+1]] = Allnode[NodeNameTmp[iii+1]][:indexNumberToRemove] + Allnode[NodeNameTmp[iii+1]][(indexNumberToRemove+1):]
            if (countII[0]==maxIndex):
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+1]," successful"
            else:
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+1]," failed"
            if (countII[1]==maxIndex):
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+2]," successful"
            else:
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+2]," failed"
            if (countII[2]==maxIndex):
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+3]," successful"
            else:
                print "Node matching edge ",NodeName[4*ii],"-",NodeName[4*ii+3]," failed"
            
        print setName, ' Creat Mesh sets (Edge1-12) Complete' 
    
            ######################################################################  
        # Collect the nodes from faces 
        
        for i in range(6):
            FaceSetLabel=setName+'_Face '+FaceName[i]
            if mdb.models[modelName].rootAssembly.sets.has_key(FaceSetLabel):
                # print 'FaceSetLabel',FaceSetLabel
                Allnode['Fnode'+FaceName[i]]=mdb.models[modelName].rootAssembly.sets[FaceSetLabel].nodes
                # print len(Allnode['Fnode'+FaceName[i]])
            else:
                Allnode['Fnode'+FaceName[i]]=[]
        for ii in range(3):
            X_Y_Z=[1,2,0,2,0,1]
            maxIndex = len(Allnode['Fnode'+FaceName[2*ii+1]])
            print 'Number of nodes :','Fnode ',FaceName[2*ii+1], maxIndex
            count = 0
            for i in range(maxIndex):
                y_1 = Allnode['Fnode'+FaceName[2*ii+1]][i].coordinates[X_Y_Z[2*ii]]
                z_1 = Allnode['Fnode'+FaceName[2*ii+1]][i].coordinates[X_Y_Z[2*ii+1]]
                # Tag the node in any case.         
                nodeLabel =setName+'_F_node_'+FaceName[2*ii+1]+'_'+str(i+1)
                mdb.models[modelName].rootAssembly.Set(
                    name=nodeLabel,
                    nodes=Allnode['Fnode'+FaceName[2*ii+1]][(i):(i+1)]) 
                # No need to go through all the target face element all the time.
                maxIndexTarget = len(Allnode['Fnode'+FaceName[2*ii]])
                #print setName,' match Face node',FaceName[2*ii],' and ',FaceName[2*ii+1],',remain ',maxIndexTarget
                for j in range(maxIndexTarget):
                    indexNumberToRemove=0
                    y_2 = Allnode['Fnode'+FaceName[2*ii]][j].coordinates[X_Y_Z[2*ii]]
                    z_2 = Allnode['Fnode'+FaceName[2*ii]][j].coordinates[X_Y_Z[2*ii+1]]
                    distance1=abs(y_2-y_1)
                    distance2=abs(z_2-z_1)
                    #print distance1,distance2,eps
                    if (distance1<=eps and distance2<=eps):
                        #print distance1, distance2
                        count = count + 1
                        # Tag if hit confirm.           
                        nodeLabel = setName+'_F_node_'+FaceName[2*ii]+'_'+str(i+1)
                        # print 'distance tolerance[ii] nodeLabel',distance,tolerance[ii],nodeLabel
                        mdb.models[modelName].rootAssembly.Set(
                            name=nodeLabel,
                            nodes=Allnode['Fnode'+FaceName[2*ii]][(j):(j+1)])
                        indexNumberToRemove = j
                        break
                # Assume a break had occured.
                # Remove the matched element in target list.
                #print indexNumberToRemove
                Allnode['Fnode'+FaceName[2*ii]] = Allnode['Fnode'+FaceName[2*ii]][:indexNumberToRemove] + Allnode['Fnode'+FaceName[2*ii]][(indexNumberToRemove+1):]
                
            if (count==maxIndex):
                print "Node matching  ",FaceName[2*ii+1],"-",FaceName[2*ii]," successful"
            else:
                print "Node matching  ",FaceName[2*ii+1],"-",FaceName[2*ii]," failed"
                print count,maxIndex
            
                
        
    def DefineBC_Cube(modelName,setName,Dimension,BCMode):
        
        Xmin=Dimension[0];Xmax=Dimension[1];Ymin=Dimension[2]
        Ymax=Dimension[3];Zmin=Dimension[4];Zmax=Dimension[5]
        BX=Xmax-Xmin;BY=Ymax-Ymin;BZ=Zmax-Zmin
        
        ######################## Start with the master nodes equations.
        
        
        Fx='Constraints Driver Fx'
        Fy='Constraints Driver Fy'
        Fz='Constraints Driver Fz'
        Sxy='Constraints Driver Shear_yx'
        Szx='Constraints Driver Shear_zx'
        Syz='Constraints Driver Shear_zy'
        Direction=['u','v','w']
        Direction2=[BX,BY,BZ]
        
        Force=((Fx , 0 , 0 ),  ( 0 , 0 , 0 ),   (0 , 0 , 0 ),   #2
                (Fx ,Sxy, 0) ,  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0 ),  #3
                ( 0 ,Sxy, 0 ),  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0) ,  #4
                ( 0 , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz) ,  #5
                (Fx , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz ),  #6
                (Fx ,Sxy,Szx),  ( 0 ,Fy ,Syz),   (0 , 0 ,Fz ),  #7
                ( 0 ,Sxy,Szx),  ( 0 ,Fy ,Syz),  ( 0 , 0 ,Fz) )  #8
    
        for i in range(7):
            for j in range(3):
                termslist=[(1.0,'Master Node '+str(i+2), j+1),(-1.0, 'Master Node 1', j+1)]
                for k in range(3):
                    if Force[3*i+j][k] != 0:
                        termslist.append((-Direction2[k],Force[3*i+j][k], j+1))
                # print termslist
                mdb.models[modelName].Equation(
                    name=str(i+2)+'-1 Master node on '+Direction[j],
                    terms=tuple(termslist))
            
    
        
        ################################# Equations for the edges.
        Sets=mdb.models[modelName].rootAssembly.sets
        
        Force2=((Fx , 0 , 0 ),  ( 0 , 0 , 0 ),   (0 , 0 , 0 ),  #x
                ( 0 ,Sxy, 0 ),  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0) ,  #y
                ( 0 , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz) )  #z
                
        FaceName=['XP','XN','YP','YN','ZP','ZN']
    
        
        for i in range(3):
            if  Sets.has_key(setName+'_Face '+FaceName[2*i+1]):
                maxIndex = len(Sets[setName+'_Face '+FaceName[2*i+1]].nodes)
            else:
                maxIndex=0
            for j in range(maxIndex):   
                nodeSetLabel_N = setName+'_F_node_'+FaceName[2*i+1]+'_'+str(j+1)                  
                nodeSetLabel_P = setName+'_F_node_'+FaceName[2*i]+'_'+str(j+1) 
                eqFaceName = setName+ '_' + FaceName[2*i+1] + '-' +FaceName[2*i] + ' face node '
                for k in range(3):
                    # if (BCMode==1):
                        # continue
                    termslist=[(1.0,nodeSetLabel_P, k+1),(-1.0, nodeSetLabel_N, k+1)]
                    for m in range(3):
                        if Force2[3*i+k][m] != 0:
                            termslist.append((-Direction2[m],Force2[3*i+k][m], k+1))
                    # print termslist
                    eqName = eqFaceName + str(j) + ' on '+Direction[k]
                    mdb.models[modelName].Equation(
                        name=eqName,
                        terms=tuple(termslist))     # error
                
        
        Force3=((Fx , 0 , 0 ),  ( 0 , 0 , 0 ),   (0 , 0 , 0 ),  #2
                (Fx ,Sxy, 0) ,  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0 ),  #3
                ( 0 ,Sxy, 0 ),  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0 ),  #4
                
                (Fx , 0 , 0 ),  ( 0 , 0 , 0 ),   (0 , 0 , 0 ),  #6
                (Fx , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz ),  #7
                ( 0 , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz ),  #8
                
                ( 0 ,Sxy, 0 ),  ( 0 ,Fy , 0) ,  ( 0 , 0 , 0 ),  #10
                ( 0 ,Sxy,Szx),  ( 0 ,Fy ,Syz),  ( 0 , 0 ,Fz ),  #11
                ( 0 , 0 ,Szx),  ( 0 , 0 ,Syz),  ( 0 , 0 ,Fz ))  #12
        NodeName=['I','II','III','IV','V','VI','VII','VIII','IX','X','XI','XII']
        
        for n in range(3):
            for i in range(3):
                if  Sets.has_key(setName+'_edge'+str(4*n+1)):
                    maxIndex = len(Sets[setName+'_edge'+str(4*n+1)].nodes)
                else:
                    maxIndex=0
                for j in range(maxIndex):   
                    nodeSetLabel_I = setName+'_E_node_'+NodeName[4*n]+'_'+str(j+1)              
                    nodeSetLabel_II = setName+'_E_node_'+NodeName[4*n+i+1]+'_'+str(j+1)      
                    eqEdgeName = setName+'_'+str(4*n+i+2)+'-'+str(4*n+1)+' edge node ' 
                    for k in range(3):
                        # if (BCMode==1):
                            # continue
                        termslist=[(1.0,nodeSetLabel_II, k+1),(-1.0, nodeSetLabel_I, k+1)]
                        for m in range(3):
                            if Force3[9*n+3*i+k][m] != 0:
                                termslist.append((-Direction2[m],Force3[9*n+3*i+k][m], k+1))
                        # print termslist
                        eqName = eqEdgeName + str(j) + ' on '+Direction[k]
                        mdb.models[modelName].Equation(
                            name=eqName,
                            terms=tuple(termslist))     
        
        
        print setName,' Define BC Complete'      
        
    ############----------------Main program

    #获得所有单元，用于判定边界
    a=mdb.models[modelName].rootAssembly
    AllinstanceNameTmp=a.features.keys()#instance name,AllinstanceName为所有单元
    AllinstanceName=[]
    for instanceName in AllinstanceNameTmp:
        if (a.features[instanceName].isSuppressed()==False) and (instanceName in a.instances.keys()):
            AllinstanceName.append(instanceName)
    print AllinstanceName
    
    Dimension=Get_Cube_dimension(modelName,AllinstanceName)
    
    print 'Xmin,Xmax,Ymin,Ymax,Zmin,Zmax=',Dimension
    
    AllBCMode=['X-Tension','Y-Tension','Z-Tension','ZY-Shear','ZX-Shear','YX-Shear']
    for i in range(len(AllBCMode)):
        if AllBCMode[i]==BCMode:
            Mode=i+1
    
    #自动建立简单step，后续再去替换或编辑
    # modelName,PartName,StepName,stepType,BCMode,Displacement,Tolerance
    
    if stepType == 'Static Step':
        mdb.models[modelName].StaticStep(name=StepName, previous='Initial')
    if stepType == 'Implicit Dynamics Step':
        mdb.models[modelName].ImplicitDynamicsStep(name=StepName, previous='Initial')
    if stepType == 'Explicit Dynamics Step':
        mdb.models[modelName].ExplicitDynamicsStep(name=StepName, previous='Initial', improvedDtMethod=ON)
        
    ReferencePoints(modelName,Dimension,Mode,StepName,float(Displacement))

    #以set判定节点对应，三个set，纱线基体
    #获得SET名称
    AllsetsNameTmp=mdb.models[modelName].rootAssembly.allSets.keys()
    AllsetsName=[]
    i=0
    for setsName in AllsetsNameTmp:
        if (setsName[0:7]=='BC-SET-'):
            AllsetsName.append(setsName)
            print AllsetsName[i]
            i+=1
    for setName in AllsetsName:
    #   定义对应节点
        MeshHandlingCube(modelName,setName,Dimension,float(Tolerance))
        
    for setName in AllsetsName:
        DefineBC_Cube(modelName,setName,Dimension,Mode)

if params["mode"]==3:
    mdb.ModelFromInputFile(inputFileName=model_name+r'.inp', name=model_name)
    create_all_elements_set(mdb.models[model_name])        
run(model_name,PartName,StepName,stepType,BCMode,Displacement,Tolerance) 
if params["mode"]==3:
    job_name=model_name+r'_pbc'
    mdb.Job(name=job_name, model=model_name, description='', type=ANALYSIS, 
        atTime=None, waitMinutes=0, waitHours=0, queue=None, memory=90, 
        memoryUnits=PERCENTAGE, getMemoryFromAnalysis=True, 
        explicitPrecision=SINGLE, nodalOutputPrecision=SINGLE, echoPrint=OFF, 
        modelPrint=OFF, contactPrint=OFF, historyPrint=OFF, userSubroutine='', 
        scratch='', resultsFormat=ODB, parallelizationMethodExplicit=DOMAIN, 
        numDomains=1, activateLoadBalancing=False, multiprocessingMode=DEFAULT, 
        numCpus=1, numGPUs=0)
    mdb.jobs[job_name].writeInput(consistencyChecking=OFF)
    # 保存数据库
    mdb.saveAs(model_name+r'.cae')
    log("PBC added successfully")  