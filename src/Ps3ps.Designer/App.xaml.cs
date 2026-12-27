using System.Windows;

namespace Ps3ps.Designer;

public partial class App : Application
{
    public App()
    {
        // Otherwise a box bound to a number swallows the "." while you type "0.5".
        FrameworkCompatibilityPreferences.KeepTextBoxDisplaySynchronizedWithTextProperty = false;
    }
}
