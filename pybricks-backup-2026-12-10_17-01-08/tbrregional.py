from pybricks.hubs import PrimeHub
from pybricks.pupdevices import ColorSensor
#from pybricks.pupdevices import Motor
from pybricks.robotics import DriveBase
from pybricks.parameters import Button, Color, Direction, Port, Side, Stop, Axis
from pybricks.tools import wait, StopWatch
import umath, urandom
from roboM import RoboTBR, MotorRobo, MotorConjunto, InterrupcaoEstrategia, pausa

stopwatch = StopWatch()

class Execucao:

    def __init__(self):
        self.__tempoInicial = None
        self.__execucaoPrograma = None
        
    def validacoes(self, robotHeroes):
        angulo = robotHeroes.hub.imu.heading()
        anguloDefinido = robotHeroes.getAnguloDefinido()
        if (anguloDefinido==None):
            return [True, 0]

        if (abs(angulo-anguloDefinido)<0.25):
            return  [True, 0]
        #elif (abs(angulo-anguloDefinido)<2):
        #    return  [True, 1]
        else:
            return [False, 0]
    
    def menu(self, robotHeroes, opcaoSelecionada=None):

        while True:
            if (robotHeroes.hub.imu.ready()) and (robotHeroes.hub.imu.stationary()):          
                wait(200)
                break
            else:
                robotHeroes.hub.light.on(Color.RED)
                #robotHeroes.hub.speaker.beep(200, 100)
                wait(100)
        
        robotHeroes.hub.speaker.beep(200, 100)
        robotHeroes.hub.light.on(Color.GREEN)
        robotHeroes.hub.system.set_stop_button(Button.BLUETOOTH)
        self.menu_options = ("1","2","3","4", "5", "6", "X")

        menu_index = 0

        while True:
            robotHeroes.hub.display.char(self.menu_options[menu_index])
            pressed = ()
            #robotHeroes.statusBateria()

            if (opcaoSelecionada==None):        
                while not pressed:
                    retValidacoes = self.validacoes(robotHeroes) 
                    if (retValidacoes[0]==False):
                        robotHeroes.hub.light.on(Color.RED)
                        #robotHeroes.hub.display.char("#")                        
                    else:
                        robotHeroes.hub.display.char(self.menu_options[menu_index])                        
                        if (retValidacoes[1]==0):
                            robotHeroes.hub.light.on(Color.GREEN)
                        elif (retValidacoes[1]==1):
                            robotHeroes.hub.light.on(Color.ORANGE)                       
                    
                    wait(5)              
                    pressed = robotHeroes.hub.buttons.pressed()
                    
                while (robotHeroes.hub.buttons.pressed()) or (opcaoSelecionada!=None):
                    wait(5)

            if (Button.CENTER in pressed) or (opcaoSelecionada!=None):
                if (opcaoSelecionada==None):
                    selecionado = self.menu_options[menu_index]
                else: 
                    selecionado = opcaoSelecionada
                    menu_index = self.menu_options.index(selecionado)
                    opcaoSelecionada = None

                if selecionado == "E" or selecionado == "X":
                    break
                else:
                    executado = False
                    robotHeroes.hub.light.on(Color.BLUE)               
                    
                    if (self.__tempoInicial==None):
                        self.__tempoInicial = stopwatch.time()

                    executado = self.problema(robotHeroes, selecionado)
                    
                    if (executado==True):
                        menu_index = (menu_index + 1) % len(self.menu_options)               
                    elif (executado!=None):
                        menu_index = self.menu_options.index(executado)              
                    else:
                        self.tempoInsuficiente(robotHeroes)
                        break
                    
                    robotHeroes.hub.light.on(Color.YELLOW)
                    
            elif Button.LEFT in pressed:
                menu_index = (menu_index - 1) % len(self.menu_options)
            elif Button.RIGHT in pressed:
                menu_index = (menu_index + 1) % len(self.menu_options)
    
    def tempoInsuficiente(self, robotHeroes):
        print("Tempo insuficiente!")
        corAlerta = [Color.GREEN, Color.YELLOW, Color.BLUE, Color.ORANGE, Color.RED] 
        robotHeroes.hub.display.char("T")
        tempo=0
        
        while (tempo<=120000):
            for i in range(len(corAlerta)):
                robotHeroes.hub.light.on(corAlerta[i])
                robotHeroes.hub.speaker.beep(200, 200)
                wait(100)
            
            tempo = stopwatch.time() - self.__tempoInicial

    def interrompida(self, robotHeroes, selecionado):
        # Chamado quando o botao de interrupcao (centro) e pressionado
        # durante uma estrategia: para tudo e volta ao menu.
        robotHeroes.pararTudo()
        print("Estrategia {} interrompida pelo botao".format(selecionado))
        robotHeroes.hub.light.on(Color.ORANGE)
        robotHeroes.hub.speaker.beep(800, 150)

        # IMPORTANTE: esperar soltar o botao. Senao o menu le o mesmo toque
        # como "selecionar" e reinicia a estrategia imediatamente.
        while robotHeroes.hub.buttons.pressed():
            wait(10)
        wait(200)

        # Volta ao menu posicionado na mesma estrategia, para repetir.
        # Para voltar sempre para a primeira opcao, retorne "1".
        return selecionado

    def problema(self, robotHeroes, selecionado):

        tempoAtual = stopwatch.time()
        tempoInicioPrograma = tempoAtual - self.__tempoInicial
        if (tempoInicioPrograma<=120000):

            executado = True
            try:
                if selecionado == "1":  
                    executado = executarEstrategia1(robotHeroes)
                elif selecionado == "2":
                    executado = executarEstrategia2(robotHeroes, tempoInicioPrograma)
                elif selecionado == "3":
                    executado = executarEstrategia3(robotHeroes, tempoInicioPrograma)
                elif selecionado == "4":
                    executado = executarEstrategia4(robotHeroes, tempoInicioPrograma)
                elif selecionado == "5":
                    executado = executarEstrategia5(robotHeroes, tempoInicioPrograma)
                elif selecionado == "6":
                    executado = executarEstrategia6(robotHeroes, tempoInicioPrograma)
                '''
                elif selecionado == "L":
                    executado = executarEstrategiaCorrecaoLixeira(robotHeroes)
                elif selecionado == "C":
                    executado = executarEstrategiaCorrecaoCompleta(robotHeroes)
                '''
            except InterrupcaoEstrategia:
                executado = self.interrompida(robotHeroes, selecionado)

            tempoFinalPrograma = stopwatch.time()
            # Corrigido: antes subtraia um tempo relativo de um tempo absoluto
            tempoExecucao = tempoFinalPrograma - tempoAtual
            tempoExecucaoTotal= tempoFinalPrograma- self.__tempoInicial
            print("Tempo de execução menu {}: {}".format(selecionado, str(tempoExecucao)))
            print("Tempo de execução total: {}".format(str(tempoExecucaoTotal)))
            return executado
        else:
            return None

    def getTempoInicial(self):
        return self.__tempoInicial

    def configuracoes(self, robotTBR):

        robotTBR.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)
        #robotTBR.motorLateralDireito.iniciar(gears=[16,16], direcaoPositiva=True, iniciarStalled=None)
        #robotTBR.motorLateralEsquerdo.iniciar(gears=[16,16], direcaoPositiva=False, iniciarStalled=None)
        #robotTBR.motorLateralDireito.moverParaAngulo(100)
        #robotTBR.motorLateralEsquerdo.moverParaAngulo(100)
        #robotTBR.motorCentralPrincipal.iniciar(direcaoPositiva=True, iniciarStalled=None)
        #robotTBR.motorCentralPrincipal.moverParaAngulo(1000)
        

        
        
        #robotTBR.setMotorAuxiliar(gears=[20, 12, 20, 20, 20, 20], parametroAngulo=1.70, anguloMaximo=60, direcaoPositiva=False)
        #robotTBR.andarParaTras(500)
        #return
        
        #robotTBR.subirRampa(45, 700, velocidade=500)
        
        '''
        robotTBR.andarParaFrente(200)
        robotTBR.motorLateralDireito.moverTempo(200, direcaoPositiva=False, wait=False)
        robotTBR.motorLateralEsquerdo.moverTempo(200, direcaoPositiva=False, wait=True)
        robotTBR.andarParaFrente(200)
        robotTBR.motorLateralDireito.moverTempo(100, direcaoPositiva=False, wait=False)
        robotTBR.motorLateralEsquerdo.moverTempo(100, direcaoPositiva=False, wait=True)
        robotTBR.andarParaFrente(200)
        '''
        robotTBR.motorLateralDireito.moverTempo(1000)
        robotTBR.motorLateralEsquerdo.moverTempo(2000)
        robotTBR.motorLateralConjunto.moverParaAngulo(-100)
        #robotTBR.andarParaFrente(500, velocidade=900)
        #robotTBR.girarAntiHorario(90, modo="MOTORESQUERDO")
        #robotTBR.andarParaFrente(100, velocidade=100)
        #robotTBR.motorLateralDireito.moverTempo(1000)
        #robotTBR.motorLateralEsquerdo.moverTempo(2000)
        #robotTBR.motorLateralDireito.moverParaAngulo(100)
        #robotTBR.motorLateralEsquerdo.moverParaAngulo(100)
        

        return True




def executarEstrategia1(robotHeroes):
    robotHeroes.zerarConfiguracoes()
    robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)
    
    # retirar trabalhadores - já começa com o acessório e braços levantados
   # robotHeroes.motorLateralConjunto.moverParaAngulo(120)
    robotHeroes.andarParaFrente(260, velocidade=500)
    robotHeroes.motorLateralConjunto.moverParaAngulo(-180)
    #robotHeroes.motorCentralPrincipal.moverParaAngulo(180)
    robotHeroes.andarParaTras(400, velocidade=500)
    #robotHeroes.motorLateralConjunto.moverParaAngulo(0)
    robotHeroes.girarHorario(60, velocidade=200)
    robotHeroes.andarParaFrente(300,velocidade=600)
    #robotHeroes.motorLateralConjunto.moverParaAngulo(-180)
    robotHeroes.motorCentralPrincipal.moverParaAngulo(250)
    robotHeroes.andarParaTras(450,velocidade=500)
    

    return True    


def executarEstrategia2(robotHeroes, tempo):
   
   robotHeroes.zerarConfiguracoes()
   robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.18, velocidadePadraoAndar=500, inLog=True)
   
   #pegar caixas
   #robotHeroes.motorLateralDireito.moverParaAngulo(10)
   robotHeroes.andarParaFrente(650, velocidade=600)
   robotHeroes.andarCurvoHorarioFrente(10,90, velocidade=50)
   robotHeroes.andarParaFrente(200,200)
#    robotHeroes.girarHorario(90, velocidade=50)
#    robotHeroes.andarParaFrente(250)
   robotHeroes.girarAntiHorario(5)
   robotHeroes.motorCentralPrincipal.moverParaAngulo(280)
   robotHeroes.motorLateralDireito.moverParaAngulo(-180, wait=False)
   robotHeroes.andarCurvoAntiHorarioTras(10, 20, velocidade=300)
   robotHeroes.andarParaTras(20, velocidade=500)
   robotHeroes.andarParaTras(450,velocidade=200)
   robotHeroes.motorLateralEsquerdo.moverParaAngulo(-180 )
   robotHeroes.girarAntiHorario(20, velocidade=100)

   #robotHeroes.girarHorario(90, velocidade=50)
   robotHeroes.andarCurvoHorarioFrente(1,120, velocidade=50)
   #robotHeroes.girarHorario(110,velocidade=200)
   robotHeroes.andarParaFrente(550, velocidade=600)

   robotHeroes.aguardarTerminoMovimento(centralPrincipal=False, centralAuxiliar=False)

   return True   
   
   
      
     
def executarEstrategia3(robotHeroes, tempo):

    robotHeroes.zerarConfiguracoes()
    robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)
    

    # robotHeroes.andarParaFrente(300, velocidade=500)
    # robotHeroes.motorLateralEsquerdo.moverParaAngulo(-120)
    # robotHeroes.
    #robotHeroes.motorCentralPrincipal.moverParaAngulo(90)

    # robotHeroes.motorLateralDireito.moverParaAngulo(10)
    # robotHeroes.motorLateralEsquerdo.moverParaAngulo(10)

   #entregar caixas teste
    robotHeroes.andarParaFrente(1350, velocidade=600)
    robotHeroes.girarHorario(75, velocidade=200)
    robotHeroes.andarParaFrente(25, velocidade=500)
    robotHeroes.motorLateralConjunto.moverParaAngulo(-90, velocidade=50)
    


    return True

                  
def executarEstrategia4(robotHeroes, tempo):

    robotHeroes.zerarConfiguracoes()
    robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)
   
    #Entregar as epis
    robotHeroes.andarParaFrente(400, velocidade=500)
    robotHeroes.andarParaFrente(20, velocidade=500)
    robotHeroes.girarAntiHorario(35, velocidade=100)
    robotHeroes.andarParaFrente(550, velocidade=100)
    
    #Deixar trabalhadores na área maker
    robotHeroes.girarHorario(35, velocidade=100)
    robotHeroes.andarParaFrente(275,velocidade=300)
    robotHeroes.girarAntiHorario(40, velocidade=100)
    
    #levar caixa maker para área 

    
    return True
    
   
def executarEstrategia5(robotHeroes, tempo):

    robotHeroes.zerarConfiguracoes()
    robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)
   
    #empurrar quebra cabeça - deve alinhar caixa com pista
      
    #robotHeroes.motorLateralDireito.moverParaAngulo(-180, wait=False)
    #robotHeroes.motorLateralDireito.moverParaAngulo(10)
    #robotHeroes.motorLateralEsquerdo.moverParaAngulo()
    
    robotHeroes.motorLateralDireito.moverParaAngulo(-180, wait=False)
    robotHeroes.andarParaFrente(1000, velocidade=600)
    
    #robotHeroes.andarCurvoAntiHorarioFrente(1,40, velocidade=100)
    robotHeroes.girarAntiHorario(40,velocidade=100)
    robotHeroes.andarParaFrente(20,velocidade=500)
    #reposicionar para empurrar o carro
    robotHeroes.andarParaTras(245, velocidade=500)
    #robotHeroes.andarParaTras(130, velocidade=300)
    robotHeroes.girarHorario(30, velocidade=100)
    #robotHeroes.girarHorario(30, velocidade=100)
    robotHeroes.andarParaFrente(650, velocidade=500)
    robotHeroes.girarAntiHorario(28, velocidade=100)
    robotHeroes.andarParaFrente(355, velocidade=500)

    #sair e baixar a bandeirinha
    robotHeroes.andarParaTras(395, velocidade=400)
    robotHeroes.girarHorario(40, velocidade=100)
    robotHeroes.andarParaFrente(320, velocidade=600)
    robotHeroes.motorLateralEsquerdo.moverParaAngulo(-130, wait=False)
    robotHeroes.girarHorario(120, velocidade=100)
    
    robotHeroes.aguardarTerminoMovimento(centralPrincipal=False, centralAuxiliar=False, lateralEsquerdo=False, lateralDireito=False)

    return True


def executarEstrategia6(robotHeroes, tempo):

    robotHeroes.zerarConfiguracoes()
    robotHeroes.iniciar(anguloPartida=0, posicaoTapete=[0,0], parametroAjusteGirar=1.0, velocidadePadraoAndar=500, inLog=True)

   # baixar gangorra e levar rampa
        
    robotHeroes.andarParaFrente(280, velocidade=500)
    robotHeroes.motorLateralConjunto.moverParaAngulo(-160, velocidade=200)
    #robotHeroes.motorLateralConjunto.moverParaAngulo(0,velocidade=100)
    robotHeroes.motorLateralDireito.moverParaAngulo(0, velocidade=100, wait=False)
    robotHeroes.motorLateralEsquerdo.moverParaAngulo(0, velocidade=100, wait=False)
    robotHeroes.andarCurvoAntiHorarioTras(20,30)
    #robotHeroes.andarParaTras(105)
    #robotHeroes.girarAntiHorario(30,velocidade=200)
    #robotHeroes.andarCurvoHorarioFrente(10,30)
    robotHeroes.andarParaFrente(320)
    #robotHeroes.motorLateralEsquerdo.moverParaAngulo(-90, wait=False)
   #robotHeroes.motorLateralDireito.moverParaAngulo(-40, wait=False)
    robotHeroes.girarAntiHorario(85, velocidade=100)
    #robotHeroes.andarCurvoAntiHorarioFrente(10,80)
    #robotHeroes.andarCurvoHorarioFrente(10,30, velocidade=200)
    robotHeroes.andarParaFrente(200, velocidade=500)
    robotHeroes.motorLateralDireito.moverParaAngulo(-190, velocidade=100, wait=False)
    robotHeroes.motorLateralEsquerdo.moverParaAngulo(-190, velocidade=100, wait=False)
    #robotHeroes.andarCurvoAntiHorarioFrente(20,60)
    robotHeroes.andarParaFrente(700, velocidade=600)
   
    robotHeroes.aguardarTerminoMovimento(centralPrincipal=False, centralAuxiliar=False)

    return True    

robotTBR=RoboTBR()
exec = Execucao()
#exec.configuracoes(robotTBR)

exec.menu(robotTBR, )
