Imports System.Drawing
Imports System.Globalization
Imports System.IO.Ports
Imports System.Linq
Imports System.Windows.Forms
Imports System.Text.Json

Namespace PenduloVB

    Public Class MainForm
        Inherits Form

        Private ReadOnly sp As New SerialPort()
        Private ReadOnly cboPuerto As New ComboBox()
        Private ReadOnly btnConectar As New Button()
        Private ReadOnly btnMover As New Button()
        Private ReadOnly btnLeer As New Button()
        Private ReadOnly btnHome As New Button()
        Private ReadOnly txtGrados As New TextBox()
        Private ReadOnly lblEstado As New Label()

        <STAThread>
        Public Shared Sub Main()
            Application.EnableVisualStyles()
            Application.Run(New MainForm())
        End Sub

        Public Sub New()
            Text = "Pendulo ESP32 - prueba de comunicacion"
            ClientSize = New Size(420, 210)
            FormBorderStyle = FormBorderStyle.FixedSingle
            MaximizeBox = False

            cboPuerto.SetBounds(12, 12, 150, 24)
            cboPuerto.DropDownStyle = ComboBoxStyle.DropDownList
            btnConectar.SetBounds(172, 11, 110, 26)
            btnConectar.Text = "Conectar"

            txtGrados.SetBounds(12, 52, 60, 24)
            txtGrados.Text = "90"
            btnMover.SetBounds(82, 51, 200, 26)
            btnMover.Text = "Mover motor (relativo, grados)"

            btnLeer.SetBounds(12, 90, 270, 26)
            btnLeer.Text = "Leer angulos"
            btnHome.SetBounds(12, 126, 270, 26)
            btnHome.Text = "Poner motor en home (0)"

            lblEstado.SetBounds(12, 164, 396, 36)
            lblEstado.Text = "Sin conectar"

            Controls.AddRange(New Control() {cboPuerto, btnConectar, txtGrados, btnMover,
                                             btnLeer, btnHome, lblEstado})

            AddHandler btnConectar.Click, AddressOf Conectar
            AddHandler btnMover.Click, AddressOf Mover
            AddHandler btnLeer.Click, AddressOf Leer
            AddHandler btnHome.Click, AddressOf Home

            CargarPuertos()
        End Sub

        Private Sub CargarPuertos()
            cboPuerto.Items.Clear()
            For Each p In SerialPort.GetPortNames().OrderBy(Function(x) x)
                cboPuerto.Items.Add(p)
            Next
            ' Por defecto COM10 (el CP210x del ESP32 en este PC)
            Dim i = cboPuerto.Items.IndexOf("COM10")
            If i >= 0 Then cboPuerto.SelectedIndex = i Else If cboPuerto.Items.Count > 0 Then cboPuerto.SelectedIndex = 0
        End Sub

        Private Sub Conectar(sender As Object, e As EventArgs)
            Try
                If sp.IsOpen Then sp.Close()
                sp.PortName = CStr(cboPuerto.SelectedItem)
                sp.BaudRate = 500000
                sp.DtrEnable = False      ' evita reiniciar el ESP32 al abrir
                sp.RtsEnable = False
                sp.NewLine = vbLf
                sp.ReadTimeout = 1000
                sp.Open()
                Threading.Thread.Sleep(500)   ' el puerto puede dar basura al abrir
                sp.DiscardInBuffer()
                lblEstado.Text = $"Conectado a {sp.PortName}"
            Catch ex As Exception
                lblEstado.Text = "Error: " & ex.Message
            End Try
        End Sub

        ' Envia {"command":c,"action":[a]} y devuelve (estado, angulo pendulo, angulo motor)
        Private Function Paso(comando As Integer, accion As Double) As (Estado As Integer, Pendulo As Double, Motor As Double)
            sp.DiscardInBuffer()
            Dim a = accion.ToString(CultureInfo.InvariantCulture)
            sp.Write($"{{""command"":{comando},""action"":[{a}]}}")
            Dim linea = sp.ReadLine()
            Using doc = JsonDocument.Parse(linea)
                Dim raiz = doc.RootElement
                Dim obs = raiz.GetProperty("observation")
                Return (raiz.GetProperty("status").GetInt32(), obs(0).GetDouble(), obs(1).GetDouble())
            End Using
        End Function

        Private Sub Ejecutar(comando As Integer, accion As Double)
            If Not sp.IsOpen Then
                lblEstado.Text = "Primero pulsa Conectar"
                Return
            End If
            Try
                Dim r = Paso(comando, accion)
                lblEstado.Text = $"Pendulo: {r.Pendulo:F2} grados   Motor: {r.Motor:F2} grados   (estado {r.Estado})"
            Catch ex As Exception
                lblEstado.Text = "Error: " & ex.Message
            End Try
        End Sub

        Private Sub Mover(sender As Object, e As EventArgs)
            Dim g As Double
            If Double.TryParse(txtGrados.Text.Replace(","c, "."c), NumberStyles.Float,
                               CultureInfo.InvariantCulture, g) Then
                Ejecutar(2, g)
            Else
                lblEstado.Text = "Grados no validos"
            End If
        End Sub

        Private Sub Leer(sender As Object, e As EventArgs)
            Ejecutar(2, 0)     ' mover 0 grados = solo leer
        End Sub

        Private Sub Home(sender As Object, e As EventArgs)
            Ejecutar(0, 0)
        End Sub

        Protected Overrides Sub OnFormClosing(e As FormClosingEventArgs)
            If sp.IsOpen Then sp.Close()
            MyBase.OnFormClosing(e)
        End Sub

    End Class

End Namespace
