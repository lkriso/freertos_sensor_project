Add-Type -AssemblyName System.Drawing
$projectDir = Split-Path -Parent $PSScriptRoot
$drawingDir = Join-Path $projectDir 'docs/wiring'
$drawing = Get-Content -LiteralPath (Join-Path $drawingDir 'drawing_ops.json') -Raw -Encoding UTF8 | ConvertFrom-Json
$bitmap = New-Object System.Drawing.Bitmap([int]$drawing.width, [int]$drawing.height)
$graphics = [System.Drawing.Graphics]::FromImage($bitmap)
$graphics.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
$graphics.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::AntiAliasGridFit
$graphics.Clear([System.Drawing.Color]::White)
$format = [System.Drawing.StringFormat]::GenericTypographic
try {
    foreach ($op in $drawing.ops) {
        switch ($op.kind) {
            'rect' {
                $brush = New-Object System.Drawing.SolidBrush([System.Drawing.ColorTranslator]::FromHtml($op.fill))
                $pen = New-Object System.Drawing.Pen([System.Drawing.ColorTranslator]::FromHtml($op.stroke), [single]$op.width)
                $graphics.FillRectangle($brush, [single]$op.x, [single]$op.y, [single]$op.w, [single]$op.h)
                if ($op.width -gt 0) { $graphics.DrawRectangle($pen, [single]$op.x, [single]$op.y, [single]$op.w, [single]$op.h) }
                $pen.Dispose(); $brush.Dispose()
            }
            'line' {
                $pen = New-Object System.Drawing.Pen([System.Drawing.ColorTranslator]::FromHtml($op.color), [single]$op.width)
                $graphics.DrawLine($pen, [single]$op.x1, [single]$op.y1, [single]$op.x2, [single]$op.y2)
                $pen.Dispose()
            }
            'circle' {
                $brush = New-Object System.Drawing.SolidBrush([System.Drawing.ColorTranslator]::FromHtml($op.color))
                $graphics.FillEllipse($brush, [single]($op.x-$op.r), [single]($op.y-$op.r), [single](2*$op.r), [single](2*$op.r))
                $brush.Dispose()
            }
            'text' {
                $style = [System.Drawing.FontStyle]::Regular
                if ($op.bold) { $style = [System.Drawing.FontStyle]::Bold }
                $font = New-Object System.Drawing.Font('Segoe UI', [single]$op.size, $style, [System.Drawing.GraphicsUnit]::Pixel)
                $brush = New-Object System.Drawing.SolidBrush([System.Drawing.ColorTranslator]::FromHtml($op.color))
                $extent = $graphics.MeasureString([string]$op.value, $font, 9999, $format)
                $drawX = [single]$op.x
                if ($op.anchor -eq 'end') { $drawX -= $extent.Width }
                if ($op.anchor -eq 'middle') { $drawX -= $extent.Width/2 }
                $point = New-Object System.Drawing.PointF($drawX, [single]$op.y)
                $graphics.DrawString([string]$op.value, $font, $brush, $point, $format)
                $brush.Dispose(); $font.Dispose()
            }
        }
    }
    $outputFile = Join-Path $drawingDir 'system_wiring.png'
    $bitmap.Save($outputFile, [System.Drawing.Imaging.ImageFormat]::Png)
    Write-Output $outputFile
} finally {
    $format.Dispose(); $graphics.Dispose(); $bitmap.Dispose()
}
